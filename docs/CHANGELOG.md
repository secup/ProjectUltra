# ProjectUltra Change Log

This log tracks all bug fixes and behavioral changes to prevent re-doing work due to lost context.

**Format:** Each entry must include:
1. What was broken (symptom + root cause)
2. What was changed (files, code)
3. How it's properly fixed (why it works, invariants)
4. Test verification (command + expected output)

Entries before 2026-11 (2026-01 to 2026-08-05; none were logged in September or October) are in
`docs/archive/CHANGELOG_2026_01_TO_08.md`, moved there unchanged 2026-12-06.

---

## 2026-12-09: Each 16-FSK tone's metric carries its own noise and signal (BUG-HANDSHAKE-CARRIERS-OUTSIDE-FILTER, its 16-FSK half)

**What was broken:** the 16-FSK soft metric (`MultiCarrierDPSKDemodulator::demodulateMfskSoft`) read one noise
level per symbol and one signal level per frame for all 16 tones. A tone that a receive filter removes (300-1800 Hz
takes 6 of the 16 tones at 500-2500 Hz) has a tiny signal and much less noise than the passband tones. A symbol
sent on it was decided, confidently, as the loudest passband noise tone. The 16-FSK CONNECT retry through
300-1800 decoded 0-2 times in 30 at any SNR. Through 300-1500 it never decoded, and neither did the session's
16-FSK-F and R1/2 DATA rungs.

**What changed:** `estimateMfskToneLevels` (`src/psk/multi_carrier_dpsk.cpp:566`) estimates each tone m's own
level, then each one is shrunk toward the mean by its OWN estimation variance (`shrinkEachByOwnVariance`,
heteroscedastic empirical Bayes):
- **Noise gain g_m:** the median over symbols of E / n_s on the cells the tone did not win, divided by ln 2.
- **Signal A_m^2:** M x (mean over the frame - mean over the cells it did not win). The neighbours' leakage cancels
  in that difference; the tones are 133 Hz apart on a 21.3 ms symbol, and the nearest leaks -25.6 dB into a tone's
  correlator. It is used as a shape on the frame's a2.

The metric then uses noise n_s g_m. The amplitude EM (`estimateMfskToneAmplitudes`, `jointMfskSoftBits`) becomes
a weighted-least-squares ratio estimator: a cell of tone m is weighted by c_m = A_m^2 / (n_m (2 A_m^2 + n_m))
(`mfskToneWeights`), so a tone that was cut adds nothing. With tones alike, everything reduces exactly to the
former metric and update. `MfskObservation` carries `tone_g` / `tone_a2` for the DATA combiner.
INV-MFSK-TONE-LLR-001.

Why the shrinkage weighs each tone by its own variance: a removed tone's near-zero signal estimate is precise. One
shared variance pulled it up to ~16 % of the mean, over its own noise ~10 dB under the passband's. The LLRs then
became confidently wrong (mutual information -2.8 bit).

Found on the way: `tools/lowsnr_floor`'s DATA rows never applied `LOW_IF`, so every DATA row "through a filter"
before this was unfiltered. They now run through the CONNECT's `receiveThroughChannel`, on the same seeds.

**Verification:**
- `McDpskNoiseBins` case 8, through OTASim's 300-1800 Hz IF filter at 20 dB:
  - LLR mutual information 0.76 with noise added before the filter (the receiver's IF), 0.7 with noise added
    after it (a transmitter cut);
  - the removed tones' SNR is under 0.1 x the passband's;
  - flat AWGN at -5 / 10 dB: every tone's gain within the derived bounds;
  - `NB_MFSK_SWEEP` reads 0.70-0.78 from -5 to 30 dB. ctest: 173/173.
- `tools/lowsnr_floor` (base = the per-carrier DPSK fix, 30-40 trials a cell). 16-FSK CONNECT:
  - through 300-1800 at 0 / 5 / 10 / 20 dB: 0 / 1 / 2 / 0 -> 28 / 28 / 27 / 22;
  - through 300-1500: 0 / 0 / 0 / 0 -> 28 / 30 / 29 / 30;
  - ITU Good through 300-1800 at 5 / 10 / 20 dB: 0 / 0 / 0 -> 25 / 28 / 20;
  - 300-2100: 30 in both.

  16-FSK DATA, AWGN through 300-1800 at -6..20 dB:
  - R1/2: 0 everywhere -> 17-28;
  - 16-FSK-F: 0 / 0 / 0 / 16 / 26 / 18 -> 17 / 17 / 21 / 28 / 27 / 25;
  - R1/4 at -3 / 0 dB: 10 / 9 -> 17 / 21.

  16-FSK DATA, ITU Good through 300-1800 at 0 / 5 / 10 / 20 dB:
  - 16-FSK-F: 0 / 0 / 2 / 8 -> 18 / 21 / 23 / 24;
  - R1/2: 0 -> 11 / 19 / 23 / 24;
  - R1/4: 12 / 16 / 19 / 26 -> 22 / 22 / 23 / 26.

  Unfiltered, at and across each floor:
  - CONNECT AWGN -14..-6: identical;
  - ITU Good -10..-2: 13 / 24 / 32 / 37 / 39 -> 12 / 23 / 32 / 37 / 37 (of 40);
  - 20 m bed -10 dB: 39 -> 40;
  - DATA AWGN R1/4 at -14 dB: 13 -> 15 (and 15 -> 14 on a second draw);
  - ITU Good 0 to +2 per cell; the bed identical.

  The bench's DATA rows behind 300-1500 stay near 0 in both arms. Its bare `StreamingDecoder` has no noise-floor
  source, so the connected OFDM-anchor test excises the passband and drops the frame (`excised=30 unpassed=0`, now
  printed on that log line). The GUI and TNC wire the carrier sense's floor in.
  Open: through 300-1800 the 16-FSK CONNECT falls with SNR, 27 / 25 / 21 of 30 at 10 / 20 / 30 dB (unfiltered
  and through 300-2100: 30 / 30 / 30), while the LLRs' information barely moves (0.76 / 0.75 / 0.73). At that
  SNR the removed tones' cells hold their neighbours' leakage rather than noise, which the per-tone
  exponential noise law does not describe. There the DBPSK CONNECT decodes first (30 of 30).
- Replay corpus: IDENTICAL (every bundle, the same frame sequence and tone-ACK detections).
- GUI (seeds 41-43, 1 KB, base = the per-carrier DPSK fix):
  - Through a narrow SSB filter, where 16-FSK loses tones (the bug), the base completed 1 of 7 runs and the
    test 6 of 6. AWGN 20 dB behind 300-1800: FAIL / 270 / FAIL -> 40 / 40 / 250 bps. Good 10 dB behind
    300-1800: FAIL / FAIL -> 50 / 100 bps. AWGN 20 dB behind 300-1500: FAIL / FAIL -> (run killed) / 30 bps.
    Most base failures are the call itself: 8-10 CONNECTs and no connection, or a connection at 126-189 s.
    The test connects on the first or second CONNECT. Which waveform carries the data behind 300-1800 then
    depends on BUG-OFDM-FILTER-CHANNEL-UNMEASURED: when the first OFDM group's members are not acquired, the
    follow crosses to MC-DPSK. Both arms run that logic, and it moves with each run's noise draw (seed 42's
    received LTS differs between the arms), so seed 42's 270 -> 40 is that crossing, not this change. Where a
    session crossed, the base's 16-FSK frames failed (76-96 16-FSK lines, no delivery) and the test delivered.
    The killed run is a harness fault, cause not yet found: twice (here and in the per-carrier DPSK A/B) a
    base arm that failed while the test arm still ran took the test arm's stations down within 0.3 s, with
    no quit line of their own. It is excluded.
  - Low SNR without a filter: AWGN -10 dB 241 / 241 / 242 s, identical in both arms. ITU Good -6 dB 426 / 694
    -> 347 / 425 s (20 / 10 -> 30 / 20 bps). Noise bed -10 dB 563 / 606 -> FAIL / 524 s. The seed-41 FAIL is
    BUG-MCDPSK-TAIL-LOST-NO-ACK (pre-existing: a burst whose last frame is lost gets no ACK and waits for the
    sender's RTO, about 40 s each; the base has 6 such stalls at Good -6 seed 42), fix in progress separately.
- TNC sweep 30 (base = the per-carrier DPSK fix, 2 seeds x 5 channels x 9 scenarios): 90/90 PASS in both, total
  11,925 -> 11,894 s (-0.3 %); every channel within 1 %; tone CONNECT_ACK heard 110/110 in both.

---

## 2026-12-09: Each MC-DPSK carrier's LLRs carry its own phase noise (BUG-HANDSHAKE-CARRIERS-OUTSIDE-FILTER, its DBPSK half)

**What was broken:** the DPSK soft bits are phase-only, scale x cos / sin of the differential phase, with one
scale per frame (per symbol since INV-MCDPSK-NOISE-BINS-001). A carrier a receive filter removed - or a fade's
notch, a filter edge, a steady QRM carrier - reads a phase no better than its neighbours' leakage and decided
with the clean carriers' confidence. Behind a 300-1800 Hz IF filter 3 of the 8 handshake carriers (500-2500 Hz)
decided at random with full weight, and the 2-codeword DBPSK CONNECT decoded 0-1 times in 30 at any SNR: the
PING was answered (the PING fix below) and the call then died in the CONNECT.

**What changed:** `MultiCarrierDPSKDemodulator::computeSoftBits` (`src/psk/multi_carrier_dpsk.cpp:1124`,
`carrier_factors`) measures each carrier's decided phase-error variance per unit noise level (each error
weighted by its symbol's noise weight w_k), shrinks it toward the frame mean by the share of the carriers'
spread its estimation does not explain (`noiseLevelProfile`, empirical Bayes; r = each carrier's relative
estimation variance (m4/m2^2 - 1)/K), and scales carrier c by sqrt(mean / var_c): the frame law 2/sigma per
carrier, capped at 20 as before. Carriers alike give exactly the former LLRs; fewer than 8 carriers (the
500 Hz profile) keep one scale. Tracked and untracked soft bits each get their own factors;
`lastCarrierFactors()` publishes the tracked ones (`multi_carrier_dpsk_demodulator.hpp:103`).
INV-MCDPSK-CARRIER-LLR-001. The law stops short of an erasure: a removed carrier's decided error is bounded by
its decision region (DBPSK scale 2.2 against 20, DQPSK 4.4), so DQPSK keeps ~0.1 bit per coded bit where an
erasure would leave ~0.6 - a concentration (von Mises) law would reach it, not made here.

**Verification:**
- `McDpskNoiseBins` case 7: through OTASim's 300-1800 Hz IF filter at 20 dB, the removed carriers' LLR
  magnitude 0.068 (DBPSK) / 0.186 (DQPSK) of the passed ones', mutual information 0.53 / 0.08 (one scale,
  derived: ~0.30 / ~-0.2); flat AWGN 0 / 10 dB every factor within 0.10 of 1. ctest 170/170.
- `tools/lowsnr_floor` (523389c5 against this, 30-40 trials a cell): the DBPSK CONNECT through 300-1800 at
  5 / 10 / 20 dB 0 / 1 / 0 -> 25 / 30 / 30, 300-1500 0 / 0 / 0 -> 20 / 29 / 30, 300-2100 at 0 / 3 dB
  12 / 26 -> 20 / 29, ITU Good through 300-1800 at 5 / 10 / 20 dB 0 / 0 / 0 -> 8 / 19 / 28. Unfiltered, at and
  across every floor: CONNECT AWGN -4..-2 0/6/24 -> 0/7/26 (of 40) and -2 29 -> 30, ITU Good -4/-2/0 5/8/18 ->
  6/10/20, Moderate 3 dB 18 -> 20, 20 m bed -2 dB 15 -> 18; DBPSK R1/4 DATA ITU Good -4..2 0/10/11/19 ->
  1/11/12/20, AWGN and the bed unchanged; DQPSK R1/4 DATA unchanged everywhere.
- Replay corpus: IDENTICAL (every bundle, the same frame sequence and tone-ACK detections).
- GUI (seeds 41-43, 4 KB, base = the PING fix): AWGN 20 dB behind 300-1800 (`--narrow-filter-wideband`)
  connects on the first CONNECT, 14.9 s (base: after 3-5 CONNECTs, 58-105 s); 300-1500 seed 42 connects
  (126 s, base never); ITU Good 10 dB behind 300-1800 seed 42 PASS 110 bps (base never connected). The file
  still fails behind 300-1800: the session's 16-FSK frames (the other half of the bug, next) and an OFDM pick
  the filter cannot carry. Unfiltered: ITU Good -2 dB, 20 m bed -4 dB, AWGN -3 dB identical in every seed;
  Moderate 3 dB 120 / 180 -> 180 / 110 bps (run-to-run spread: the OFDM data path is the same code).
- TNC sweep 29 (base = the PING fix, 2 seeds x 5 channels x 9 scenarios): 90/90 PASS in both, total 11,903 ->
  11,847 s (-0.5 %); every channel within 4 % (ITU Good 10 dB -3.9 %, AWGN 3 dB +1.2 %); tone CONNECT_ACK
  heard 110/110 in both.

---

## 2026-12-09: The monitor's tone CONNECT_ACK test runs as one CTest per arm

**Broken:** CI's sanitizer job timed out `MonitorStation_tone` at its 1200 s guard (run 48335654687,
on the PING fix 667868d5). Its four arms (the call's domain, another call's, a data ACK, a CONNECT
without the flag) ran in one process: 654-918 s under ASan on the three runs before, past 1200 s on a
runner ~1.6x slower (the other monitor tests ran ~1.6x their usual time on it too). A test that fails
on runner speed, not code.

**Changed:** `tests/test_monitor_station.cpp` `testToneConnectAck(only_arm)` runs one arm, each on
the seed it had (31 + arm); `tests/CMakeLists.txt` registers `MonitorStation_tone0`..`tone3`; the
`test_monitor_station info toneN` dispatch. Coverage is unchanged; the arms run in parallel.

**Verified:** `ctest -R MonitorStation_tone` 4/4 pass locally (Release).

---

## 2026-12-09: The PING verdict reads each bin over the receiver's own noise and leaves out the bins its filter removed (BUG-PING-SSB-FILTER-TRAINING-UNSEEN, fixed)

**What was broken:** the PING check's noise arm (INV-PING-SPECTRAL-001) assumes one noise level in every bin of a
slot. Behind an SSB filter the bins outside the passband hold no noise of their own, only the rectangular
correlators' leakage from the passband: the same few edge samples in every bin, so they move together. Three
things followed through a 1.8 kHz filter (300-2100 Hz): the OFDM LTS-pair test read noise alone as an OFDM anchor
(202 of 1000 filtered-noise windows); the excision's median fell among the empty bins and excised the passband
(10-30 bins at 1.8-1.2 kHz); and the PING's training went unseen (`train_visible=0`). A PING was then neither a
noise gap nor answered: through 300-2100 Hz 14-18 of 20 PINGs answered on AWGN, 10-17 on the 20 m noise bed,
11-18 on ITU Good (unfiltered 19-20 / 20 / 15-20). Through narrower filters (300-1800, 300-1500, 900-2100) a
wideband caller never connected (Windows, 2026-12-08: AWGN 20, never a PONG).
**Changed:**
- `SpectralCarrierSense::noiseFloorShape` (`spectral_carrier_sense.cpp:544`, published at the end of each
  `learn()` once the floor is ready): the learned per-bin floor (`NoiseFloorShape`: first bin's Hz, bin width,
  FFT size, floor), shared read-only.
- `ping_gap_spectral::binNoiseFor` (`ping_gap_spectral.hpp:368`): each correlator's noise is the floor through
  its Dirichlet kernel, the negative-frequency image included; the part inside its main lobe (|g - f| < fs/n) is
  its own, the rest leakage. A bin whose own noise is under its leakage (outside the receive filter) is left out
  of every test; the others are divided by their noise, so each reads unit noise and the laws hold as derived.
  `evaluate` (`:477`) takes the floor; the excision median runs over the kept bins only; the OFDM pair test
  (`ltsPairStatistic`, `:172`) takes the kept-carrier mask; `Verdict::unpassed` counts the left-out bins, logged
  as `unpassed=` on the PING check line.
- The floor is the one learned BEFORE the frame's up chirp: `StreamingDecoder::noise_floor_history_` keeps each
  fed chunk's floor snapshot keyed by its first absolute sample, trimmed to the ring, and
  `noiseFloorBeforeLocked` (`streaming_decoder.cpp:1572`) gives the one in force 2 x (gap + chirp) before the
  frame's sync (`streaming_ofdm_decode.cpp:845`). `setNoiseFloorSource` (`streaming_decoder.hpp:750`) is wired
  for every decoder (`modem_engine.cpp:64`, `modem_dual_listen.cpp:224`, `:442`). With no floor before the frame
  every bin is read as received (the old behaviour).
- `tools/ping_verdict_bench`: `--rx-filter LOW-HIGH`. `tools/gui_qso_scenario.sh`: `--narrow-filter-wideband`
  runs a wideband caller behind a filter under the 70 % edge (to measure the edge itself); the guard's reason
  is now the CONNECT, not the PING.
**Why the pre-frame floor:** the first version read the live floor and regressed: the carrier sense learns a weak
frame into its floor while it plays (a CONNECT's DPSK carriers near 0 dB per bin pass its per-bin noise test;
3.5 s of one fills 41 of its 48 history blocks), so the frame's own carriers read as noise - through 300-2100 Hz
at 0 dB, 11 of 20 undecodable CONNECTs after a PONG were called PINGs (base 0). Measured with a standalone
probe of `SpectralCarrierSense` (in-band DBPSK at -3 dB or more: busy, floor frozen; at -6 / -9 dB: not busy,
the carrier bins' floor rises x2.3 / x1.7 over 10 s). That is the carrier sense's design (it learns what it
cannot tell from noise), not a bug; the verdict must not read a floor the frame itself fed.
**How it's properly fixed:** each test's law assumes unit noise per bin; scaling by the receiver's measured noise
in that bin makes it so for any filter slope or audio-chain tilt, and a bin with no noise of its own carries no
information about the window and is dropped. Ratios only (INV-RX-LEVEL-001). INV-PING-SPECTRAL-001 item 8.
**Test verification:**
- CTest `PingGapSpectral` 113/113 (new: `testReceiveFilter` - 300-2100 Hz keeps 6 of 8 carriers, misjudges 0;
  filtered noise: OFDM anchor 0/1000 (202/1000 without the floor), concentrated / training visible /
  informative 0/1000; end to end a filtered PING at -6 dB answered 4/4 at rx gain -40, 0, +10 dB). Full ctest
  170/170. Replay corpus IDENTICAL.
- `tools/ping_verdict_bench`, 20 trials per cell, base / fix (PING answered, fresh): through 300-2100 Hz
  AWGN -12..0 dB 14/18/18/18/20 -> 20 at every level; 20 m bed 15/10/13/16/17 -> 20/19/19/20/20; ITU Good
  11/13/18/16/18 -> 15/19/20/20/20 = the unfiltered row. Unfiltered cells within 1-2 of base. A CONNECT after
  a PONG through the filter at 0 dB called a PING: 0 -> 0 (the live-floor version: 11). At -12 / -6 dB, where
  the CONNECT's payload is invisible, 14-15 -> 19-20 of 20, the unfiltered count (20 / 17-18). OFDM anchor at
  0 dB through the filter read as a PING 13-14 -> 18-19 of 20 on AWGN, 11-13 -> 17-18 on the bed (unfiltered
  9-13 / 13-16): the filter hides 21 of its 59 carriers (residual, INV-PING-SPECTRAL-001 item 8).
- GUI A/B (`tools/gui_qso_scenario.sh --cfo-hz 7.3 --rx-filter 300-2100`, 1 KB, seeds 41-45, main 0690e594 vs
  the fix): 20 m bed -6 dB: PING retries 7 -> 0, PONG 10.4-10.9 s every seed (base 10.6-113 s), connect at
  ~40 s every seed (base 40-142 s, mean 75), transfers 2/5 -> 3/5 PASS. ITU Good -6 dB: retries 3 -> 1, both
  0/5 transfers in 707 s. Unfiltered (seeds 41-43): AWGN 0 dB identical (70 bps, 250 s); Good 5 dB equal on
  two seeds, one 47 -> 73 s from a data frame lost in a fade at 40 s (the PING check ran only in the handshake,
  5 times in each arm).
- Narrow filters, the fix (AWGN 20, 4 KB, seeds 42-43, `--narrow-filter-wideband`; base never got a PONG,
  2026-12-08): 300-1800, 300-1500 and 900-2100 PONG first try (9.4-9.7 s) in 6 of 6, then the CONNECT
  does not decode: 300-1800 seed 42 connected after 8 CONNECTs (202 s), the other 5 never (10 each). Filed as
  BUG-HANDSHAKE-CARRIERS-OUTSIDE-FILTER (the handshake's carriers and tones run 500-2500 Hz; one LLR scale
  per frame gives the removed ones full weight).
- TNC sweep 28 (`tools/tnc_scenario.py`, 9 scenarios x 5 channels x seeds 44-45, base 7dba3b10 vs the fix's
  tip, so the fallback-marker fix 01e9da22 too): 90/90 PASS both arms, total 12095 -> 11793 s (-2.5 %; ITU
  Good 5 dB -8 % from three seed-45 runs 38-71 s faster, the other channels within +-1.6 %), tone CONNECT_ACK
  heard 110/110 both. A mis-throttled bench loaded the machine for ~90 s during AWGN 3 dB cases of both arms
  (AWGN 3 dB total -0.5 %).

## 2026-12-09: A fallback lock is a group start only when noise could not have made it (BUG-NARROW-FIRST-ANCHOR-FALSE-FALLBACK, fixed)

**What was broken:** after the connect a 500 Hz receiver waits for the first burst's full chirp anchor. When
the dual-chirp search finds nothing, the light-LTS fallback (`SyncController::detectFullAnchorFallback`)
accepts the best warm-LTS DATA sync over 0.50 (0.44 after a streak of rejections). Behind a 500 Hz IF filter
noise alone scores 0.35-0.62 there (median 0.41, 6.5 % of passes reach 0.50), and half of those noise locks
read the group-start marker's sign (the sign of Re(P), a negated LTS1). A latched marker sizes the frame as a
whole connected burst member (`selectDecodeSampleRequirement` -> `ConnectedOFDMBurst`), skips the
first-codeword LLR check and arms group accumulation (UNPROVEN_MARKER): the receiver spent a 4.6 s frame and
a phantom group on noise while the chirp of the session's first burst went by. That group was lost and the ARQ
timeout cost 18-35 s (GUI 2026-12-08, 2 of 12 runs at 500 Hz). An unmarked noise lock costs half a
preamble (the control peek rejects it). Census of the GUI logs since 2026-12-07: ~140 500 Hz fallback locks,
1 of them a real frame (corr 0.99); wideband 184 decoded, 2 real weak-marker groups at 0.46 and 0.48.
**Changed:**
- `signal_policy::ltsPairNoiseExceedance` / `ltsPairNoiseThreshold` (`signal_policy.hpp:178-220`): the
  noise law of the warm-LTS score, P(max >= t) = R n t^2 (1 - t^2)^(n - 1), n = carriers x (FFT + CP) / FFT
  independent samples per symbol with the noise confined to the signal's band (the worst case: an IF filter
  as narrow as the signal), R = the symbols searched (`OFDMChirpWaveform::kDataSyncSearchSymbols`, 8). The
  bar is the score noise reaches once per hour of searching:
  `connectedSearchPassFalseLockBudget(CORRELATION_STEP, fs)`, one false group start per hour, now shared with
  the structure detector (INV-SYNC-STRUCT-004; its local constant is gone). 0.703 at 500 Hz (n 22.97), 0.461
  wideband (n 64.5).
- `IWaveform::groupStartMarkerNoiseThreshold` / `releaseGroupStartMarkerLatch`
  (`waveform_interface.hpp:270-278`; OFDM `ofdm_chirp_waveform.cpp:1339`). After a fallback accept
  (`sync_controller.cpp:780`) a latched marker under the bar is released and logged ("Fallback lock's
  group-start marker dropped"): the frame is judged as an unmarked one (control peek, first-codeword check).
  The demodulator still undoes the negated LTS1 it saw. INV-SYNC-STRUCT-007.
- `detectDataSync` names its search spans (`kDataSyncSearchSymbols` 8, `kDataSyncQuietSearchSymbols` 4,
  `ofdm_chirp_waveform.hpp:144`), so the law and the search cannot drift apart.
**Measured:**
- The law against the real detector (`StreamingSignalPolicy`, `test_lts_pair_noise_law`): 400 passes of
  `detectDataSync` on in-band noise per geometry. 500 Hz: P(score >= 0.50) 6.3 % measured vs 8.3 % by the law;
  wideband P(>= 0.30) 17 % vs 12 %. No pass reaches either bar.
- Real 500 Hz frames clear 0.70 down to about -6 dB in-band. Wideband: of the 1 150+ fallback locks in the
  GUI logs, 3 fell between the old 0.40 floor and 0.461, two of them real groups (0.46, 0.48).
- Replay corpus (`tools/replay_corpus.sh`, 7dba3b10 vs this change): IDENTICAL, every bundle decodes to the
  same frames and tone-ACK detections.
- GUI A/B, 25 pairs, 7dba3b10 vs this change, seeds 41-50 (wideband 41-45): 500 Hz AWGN 20 dB (7.3 Hz) and
  ITU Good 10 dB (0 Hz) behind a 500 Hz IF filter, 2 KB, and wideband ITU Good 5 dB. 50/50 PASS. 500 Hz total
  1 573 -> 1 539 s (-2.2 %), ARQ timeouts 1 -> 0, first group ACKed at 14.8 / 14.9 s mean. The test arm
  released 48 noise markers; no run lost a first group in either arm (the loss has become rare since
  2026-12-08), so the A/B shows the change costs nothing. Wideband Good 5 dB 472 -> 484 s, the fix never
  fired there (0 fallback locks in both arms): fading spread.
**Tests:** `StreamingSignalPolicy` (the budget, the thresholds, the exceedance at the bar, monotonicity, the
waveform's bar equals the law, the law against `detectDataSync` on in-band noise). ctest 170/170.

## 2026-12-09: The monitor reads a tone CONNECT_ACK (BUG-MONITOR-TONE-CONNECT-ACK, fixed)

**What was missing:** a listen-only monitor (GUI Monitor window, TNC `MONITOR ON`, `ultra prx --monitor`)
decoded no tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001): it showed the CONNECT, then nothing until the
session's traffic, and followed the session without the connect pick (each OFDM group's descriptor declares
its rung, so files still arrived). It never showed that the call was answered, nor with what.
**Changed:**
- The monitor's session follower waits for the tone as the initiator does
  (`SessionFollower::waitForToneConnectAck` / `endToneConnectAckWait`, `monitor_station.cpp:331` / `:341`). A
  CONNECT with `CONNECT_TONE_ACK_OK` sets the initiator's receiver listening in the call's CRC domain
  (`connectAckCrcDomain`) on the call's band, at the widest-span candidate floor with the word's
  field-validity predicate (`makeReceiver`, `:732`). It listens for the initiator's longest window,
  `connectAckToneWindowMs` (`:125`): the retry interval for the DBPSK handshake frame plus the retry's
  back-off. Each CONNECT retry it hears restarts the wait; the CONNECT_ACK (tone or frame) or the session's
  first traffic ends it. A new station action does this, `StationAction::ConnectAckToneWait`
  (`station_action.cpp:101` -> `ModemEngine::expectConnectAckTone`).
- A tone the monitor reads is followed as the CONNECT_ACK frame it replaces
  (`MonitorStation::handleToneConnectAck`, `:1318`, through the new shared `v2::connectAckFrameOf`,
  `connect_ack_tone.hpp:118`, which `Connection::handleConnectAckTone` now uses too). Both receivers get the
  pick, the initiator's receiver connects, and the monitor shows `CONNECT_ACK #8EE7AD -> ALPHA (tone, 25 ms
  symbols): OFDM-CHIRP QPSK R1/2, 8 codewords/frame, peer SNR 14.0 dB`. The responder still appears by its
  address (or the callbook's `~CALL`) until its first IDENT, which comes at once after a tone answer
  (INV-STATION-ID-001).
- No PONG prior for the monitor's search: a bare chirp names no station, so the monitor cannot tell the
  PONG's reading from the PING's. It searches the whole +-100 Hz range, and the tone seeds no receiver's CFO.
  Its line shows no CFO either: a tone pins its carrier only to half a hypothesis step (1.25 Hz at 200 ms
  symbols, 10 Hz at 25 ms, 21 Hz at 12 ms), not to the tenth of a hertz the column shows for decoded frames.
- Two helpers moved out of `Connection` into `connection_policy`, with unchanged arithmetic:
  `handshakeControlFrameAirtimeMs` (`connection_policy_timing.hpp:528`) and `connectRetryIntervalMs`
  (`connection_policy_arq.hpp:143`). The monitor prices a call it heard with them.
- `tools/monitor_qso_gate.sh` counts tone CONNECT_ACKs separately: keyed by the responder vs read by the
  monitor (a tone has no frame bytes to match).
**Measured (`ultra prx --monitor`, main 4f6d54d4 vs this change, the same recorded monitor audio):** 10 calls
from the tone CONNECT_ACK and early-ID GUI runs: wideband AWGN 20 x 4, 500 Hz AWGN 20 x 4, AWGN 0 (MC-DPSK
16-FSK-F), ITU Good 10 (21 KB). Each now shows its tone CONNECT_ACK with the pick the responder sent. Every
other event (type, stations, seq) is identical. The intercepted files are identical too: 9 CRC OK and the
same 21 KB transfer incomplete in both arms. In two runs the responder's first IDENT is shown from the scout
instead of from its session receiver. That receiver still decodes it (log: `rx4 ... OFDM control IDENT
decoded`, CFO certified -7.80 Hz), now in the same 20 ms block as the scout, which reports first.
GUI monitor gate (`tools/monitor_qso_gate.sh --channel awgn --snr-db 20 --seed 42 --file-kb 2 --cfo-hz 7.3`):
PASS, every frame either station decoded matched by the monitor, 0 unexplained, the tone CONNECT_ACK keyed 1 /
read 1, the intercepted file EXACT.
**Tests:** `MonitorStation_follower` (the wait armed, re-armed by a retry, ended by the CONNECT_ACK and by
traffic, no wait without the flag; the window wideband and 500 Hz) and `MonitorStation_tone` (new, end to
end: a real tone in the call's domain is shown once with its pick, no CFO; one in another call's domain, a
data ACK and a tone after a CONNECT without the flag show nothing). ctest 170/170.
TNC sweep 27 (the two stations carry the change too; 5 channels x 9 scenarios x seeds 44/45, main 4f6d54d4 vs
7dba3b10): 90/90 PASS in both arms, total 11 819 -> 11 969 s (+1.3 %, single runs +-38 s both ways), tone
CONNECT_ACKs keyed 110 / heard 110 in both, station IDs 309 / 311.

## 2026-12-09: The tone CONNECT_ACK is sized on the CONNECT's reading (BUG-CONNECT-ACK-TONE-STALE-STAIRCASE, fixed)

**What was broken:** the responder keyed its tone CONNECT_ACK on the tone-ACK staircase, which StationCore
fed from the binding's `after_rx_data` hook - after `protocol.onRxData`, inside which the CONNECT_ACK is keyed.
A station's staircase had seen no frame of the call, so every first tone CONNECT_ACK went out at the 25 ms
baseline (850 ms), whatever the CONNECT read. GUI gate, AWGN -10 dB, seeds 42/43 (main cc4cddf5 vs 8e51c31e):
the CONNECT read -15.7 / -15.2 dB, the 25 ms tone went unheard, and the connect took one more CONNECT
(answered by the frame): 69 / 67 s vs 41 / 41 s; Good -8 dB seed 42 124 vs 97 s (seed 43 heard it, 37 vs 41).
**Changed:**
- `ModemProtocolFrontendHooks::before_rx_data` (`modem_protocol_binding.hpp:38`), called before `onRxData`
  (`:91`) and before `onBurstGroupReceived` (with the group's reading, computed once for both hooks).
- `StationCore::install` (`station_core.cpp:60`) feeds the staircase from `before_rx_data`; the front ends'
  `after_rx_data` (GUI monitor log / advisory, TNC telemetry and SN) is unchanged.
**Why it is right:** the reply to a frame must be sized on that frame (INV-TONE-ACK-006); the burst path
already fed the staircase before the group's ACK for exactly this reason. At the floor the CONNECT's reading
now picks the 200 ms rung, a 6.8 s tone that is not shorter than the 4.9 s frame, so the frame goes, as on
main. An MC-DPSK ACK keyed inside `onRxData` now reads the turn's last frame too (min(median, latest): only
ever longer, never shorter).
**Test:** `ConnectAckToneStation` (new, `tests/test_connect_ack_tone_station.cpp`): a StationCore station
hears a tone-capable CONNECT at -3.5 dB in-band (reads -4.9 dB, the 50 ms rung) and keys the 50 ms tone
(91,200 samples); before the fix the 25 ms one (50,400). Full ctest 169/169.
GUI gate, 1 KB, 7.3 Hz, main cc4cddf5 vs 7bbe3861 (same seeds, run in pairs; before the fix in brackets):

| case | main | fix | connect main / fix |
|---|---|---|---|
| AWGN -10 s42 | 241 s | 243 s (276) | 41.0 / 41.0 s (69) - the frame, as main |
| AWGN -10 s43 | 241 s | 241 s (272) | 41.0 / 41.0 s (67) |
| Good -8 s42 | 794 s | 733 s | 73 / 92 s - a 100 ms tone, heard |
| Good -8 s43 | 623 s | 508 s | 41.1 / 41.1 s |

8/8 PASS; AWGN -10 is main's to the second. Good -8 is two fading pairs (single runs spread 449-794 s): no
regression shown, no gain claimed. TNC sweep 26 (main cc4cddf5 vs 7bbe3861, 5 channels x 9 scenarios x seeds
44/45, real time): 90/90 PASS both, total time -3.9 % (12351 -> 11872 s), 110 tone CONNECT_ACKs keyed and 110
heard; DISCONNECT retransmissions 16 in each arm (as in sweep 25); the largest gaps (AWGN 3 dB +28/+31 s) are a
DISCONNECT and a data turn lost at the OFDM floor, not ACK length (the new arm's ACKs were the same or shorter).

## 2026-12-09: The tone CONNECT_ACK is searched at the PONG's carrier offset (INV-HANDSHAKE-TONE-ACK-001 rule 6)

**What it was:** before the session no decoder holds a tracker value, so the initiator's wait for a tone
CONNECT_ACK searched the whole +-100 Hz acquisition range: at the 200 ms symbols the staircase keys near
the floor, ~80 carrier hypotheses, each a chance for noise to pass the call's CRC domain or to outscore the
tone. The PONG had already measured that link's dial offset (its dual chirp, to within the multipath
phantom bound: 4.8 Hz wideband, 2.0 Hz at 500 Hz); the tone was checked against the reading once heard
(the CFO seed, 2026-12-08) but not searched there.
**Changed:**
- `StreamingDecoder::setToneAckHandshakePrior` (`streaming_decoder.hpp:359`) and the tone prior block of
  `StreamingDecoder::feedAudio` (`streaming_decoder.cpp:397`): with no tracker value, a finite handshake
  prior is searched +- its bound; INV-CFO-007's offset and an expired window's widening apply after it, as
  before. The setter stores the bound, then the prior with release; the feed acquires the prior, then
  reads the bound (two relaxed stores could reach an ARM feeder out of order: the new prior with the
  previous bound, 0 Hz on the first call - one hypothesis; found in review).
- `ModemEngine::expectConnectAckTone` (`modem_engine.cpp:863`) hands every decoder the PONG's reading
  (`last_probe_cfo_hz_`: NaN until a PONG is heard, reset when a session ends) and its phantom bound while
  waiting, NaN when the wait ends; its log line names the search (`searched at X +- Y Hz`).
**Why it is right:** the CONNECT_ACK comes from the station that sent the PONG, over the same link, seconds
later; the PONG's chirp carries that link's offset to within the phantom bound, the bound a data ACK's wait
already searches around an uncertified tracker value. A link that moved (a clock jump) costs one window:
it expires and the retry's window searches the whole range (`consecutiveExpiredWindows`). The candidate
floor stays the widest span's (2.2): fewer chances for noise, not a lower threshold. A tone heard on the
PONG-centred grid also reads the offset on the PONG's value rather than the nearest 5 Hz point.
**Test:** `DualListenEngine` (`toneConnectAckSearch`, `test_dual_listen_engine.cpp:310`): BRAVO's PONG and
tone CONNECT_ACK (100 ms symbols) at 7.3 Hz - searched at 7.30 +- 4.8 Hz and heard at 7.30; without the
PONG searched at 0 +- 100 and heard at 5.0 (the nearest hypothesis, within half a 5 Hz step). Full ctest
168/168. TNC sweep 25 of the branch before this change (main cc4cddf5 vs 5c2da286, 5 channels x 9
scenarios x seeds 44/45): 90/90 PASS both, total time -1.1 %, 110 tone CONNECT_ACKs keyed, 110 heard; the
one large gap (short, Good 5 dB, seed 45, 94 -> 253 s) is the connect pick's scatter (fading index 0.35
vs 0.51 -> QPSK R1/4 vs R1/2), not the tone.

## 2026-12-08: The CONNECT_ACK as one tone burst (INV-HANDSHAKE-TONE-ACK-001; WIRE BREAK)

**What it was:** the CONNECT_ACK frame sits on the critical path of every connect: 3.3 s (FAST) / 5.0 s
wideband, 6.0 / 9.5 s at 500 Hz, and it carries little more than the responder's pick.
**Changed:**
- `protocol/connect_ack_tone.hpp`: the pick as a 32-bit word in the tone ACK payload's CRC-covered bits
  (waveform, modulation, rate, codewords, rung, forced, PHY mask, reading in 2 dB, fading in 0.2, transmit
  release rounded up to 40 ms). The tone codec takes a CRC domain (data ACKs domain 0, bit-identical); a
  CONNECT_ACK verifies in `connectAckCrcDomain(initiator, responder)` only, at that call's initiator.
- Initiator: `CONNECT_TONE_ACK_OK` (CONNECT flags bit 7); after each CONNECT every decoder verifies in the
  call's domain on the call's band until the next retry (widest-span floor); a decoded word is handled as
  the frame it replaces. Responder: the tone when the CONNECT asked and it is shorter than the mirrored
  frame (FAST or robust), else the frame; a replay re-keys it.
- The CFO reference (found in the first GUI run of the change, fixed before the A/B): the CONNECT_ACK
  frame's dual chirp seeded the initiator's session CFO (INV-CFO-006); with a tone it entered unseeded and
  its tone-ACK monitor searched +-100 Hz for the whole session. `ModemEngine::notePingHeard` now keeps the
  PONG's chirp reading and `noteConnectAckToneHeard` seeds the session from it when the tone's CRC-verified
  carrier hypothesis agrees (half a hypothesis step plus the chirp's phantom bound); never from the coarse
  tone alone (half step 21 Hz at 12 ms). `peer_cfo_hz_` / `peer_cfo_known_` are atomics (a tone CONNECT_ACK
  enters the session on the feed thread).
- The responder's call is no longer on the air at the connect: its first IDENT is due at once
  (INV-STATION-ID-001 (6)). GUI 2026-12-08 (2bffd26b, seed 42, monitor listening): it went ahead of a tone
  ACK 11 s into the session (AWGN 20 wideband, 1.6 s with the encoder's first chirp), 29 s (500 Hz, 1.3 s),
  25 s (AWGN 0 MC-DPSK, 5.0 s), 10 s (ITU Good 10, 21 KB); the monitor decoded it in all four and named the
  pair from then on. Cost on these short files: AWGN 20 36 s (35 without, 37 base), 500 Hz 66 (63 / 67),
  MC-DPSK 153 (148 / 171): a one-time ~1-5 s.
**Measured (GUI gate, 2 KB, base a16ae113 vs 30d24d38, paired, seeds 42-44, peak-limited TX; connect = the
initiator's "Connecting" to "Connected"):**

| Case | Connect base -> tone (mean s) | Elapsed sum base -> tone (s) | Result |
|---|---|---|---|
| AWGN 20, 7.3 Hz (OFDM) | 11.11 -> 8.72 | 113 -> 106 | 3/3 PASS both |
| ITU Good 10, 7.3 Hz (OFDM) | 13.42 -> 9.85 | 138 -> 140 | 3/3 |
| AWGN 3, 0 Hz (MC-DPSK) | 14.47 -> 10.32 | 249 -> 242 | 3/3 |
| AWGN 0, 7.3 Hz (MC-DPSK) | 22.00 (median 15.61) -> 11.11 | 473 -> 442 | 3/3 |
| 500 Hz AWGN 20, IF filter | 20.34 -> 15.80 | 210 -> 230 | 3/3 |
| 500 Hz ITU Good 10, IF filter | 23.82 -> 17.51 | 313 -> 300 | 3/3 |

Every test run keyed and heard the tone (18/18), no CONNECT retry in either arm, the initiator seeded from
the PONG within 0.15 Hz of the base's CONNECT_ACK seed and armed its ACK monitor at +-4.8 Hz (as the base).
Elapsed total 1496 -> 1460 s (-2.4 %; a 2 KB file makes the connect a large share). The two slower 500 Hz
test runs: one lost its first group to BUG-NARROW-FIRST-ANCHOR-FALSE-FALLBACK, which the base hit on another
seed (one per arm); the other is data-phase spread. The monitor (`--monitor-listener`, `prx --monitor`)
follows all six tone sessions to a CRC-OK file, naming the responder only by its hash
(BUG-MONITOR-TONE-CONNECT-ACK) until its IDENT.
**Tests:** `FrameV2` `test_connect_ack_tone_word`, `Protocol` `test_tone_connect_ack`, `DualListenEngine`
`peerCfoAfterToneConnectAck`, `ConnectionAdaptive` `test_station_id_leads_the_data_burst` (first-early arm).

## 2026-12-08: Station identification every 8 minutes and in the close (INV-STATION-ID-001)

**What was missing:** a session named its stations only in the CONNECT / CONNECT_ACK. Amateur rules ask for
the call at least every ten minutes and at the end of a contact (e.g. 47 CFR 97.119(a)), so any transfer
longer than ten minutes broke them, and a tone CONNECT_ACK (next entry) names nobody.
**Changed:**
- `frame_v2`: a callsign packed base 39 into a control frame's 6 payload bytes (`packCallsign48` /
  `unpackCallsign48`; A-Z 0-9 '/' '-', 8 characters) under `Flags::STATION_ID`, in the new `IDENT` (0x18),
  the DISCONNECT and the close's ACK (`makeCloseAck`); `stationIdOf` accepts one only when it hashes to the
  frame's source; `isDisconnectAck` requires it (a SACK whose base is 0xFFFF is never one).
- `Connection`: an IDENT at the head of the station's next transmission once 8 min have passed: the sender's
  ahead of its next data burst (the round's deadline moves out by its airtime: the play head on wideband,
  `SelectiveRepeatARQ::extendTransmittedDataFrames` on MC-DPSK / 500 Hz), the receiver's ahead of a
  group-boundary tone ACK when it costs that ACK no staircase rung, and ahead of any ACK past 9.5 min. An
  IDENT whose audio never went out (a dropped or superseded deferred ACK, a refused burst) is due again.
- `StationCore` keys it in the same audio buffer (`ModemEngine::renderStationIdent`: no reply-arrival seed,
  the DISCONNECT-ACK one-shot kept); a received ID logs `STATION ID: <call>`; the Monitor names stations from
  it. Gate hook `ULTRA_STATION_ID_INTERVAL_MS` (it can only shorten the interval).
**Measured (GUI gate, seed 42, an ID every 20 s against the default; worktree at a16ae113):**

| Channel | ID arm | Base | IDs sent (burst / ACK) | Heard by the peer |
|---|---|---|---|---|
| AWGN 20, 21 KB, monitor | PASS 3140 bps | PASS 3260 | 2 / 2 | BRAVO heard 2/2; the monitor 4/4 (both calls) |
| ITU Good 10, 8 KB | PASS 1060 | PASS 1160 | 2 / 2 | BRAVO 2/2, ALPHA 1/2 |
| AWGN 0 (MC-DPSK), 2 KB | PASS 40 | PASS 70 | 14 / 15 | BRAVO 12/14, ALPHA 15/15 |

An ID every 20 s is 24x the real rate: on MC-DPSK an IDENT costs 2.5-5.0 s of air (~1 % at 8 min), on
wideband OFDM 0.4 s (the first one 1.6 s: the encoder's first OFDM frame carries the full chirp). No
retransmission came from an ID (AWGN 20: 10 vs 11 in the base, all rate-climb losses). On wideband OFDM the
data sender does not hear the receiver's IDENT ahead of a tone ACK: its warm OFDM search is suppressed while
its ACK monitor is armed (the ACK-listen guard against tone false locks). The rule is that the call is on the
air; a third station decodes both (above), and the peer hears the other's call in the close.
**Tests:** `FrameV2` (packing, the three carriers, the source-hash check, the SACK at 0xFFFF),
`ConnectionAdaptive` `test_station_id_leads_the_data_burst`, `MonitorStation_*` (the close's ACK).

## 2026-12-08: The FAST first CONNECT's 6 dB threshold measured (`lowsnr_floor --fast-policy`; no behaviour change)

**Question:** at a true AWGN 10 dB the PONG reads 5 dB, under the 6 dB the initiator needs to send its
first CONNECT as the FAST frame (INV-HANDSHAKE-FAST-001), so every such session pays the robust frame
(~3.5 s wideband, ~6.9 s at 500 Hz) although the FAST frame decodes down to ~0 dB there. The threshold had
no measurement behind it.
**The bound (geometry only):** a FAST exchange saves 2 (T_robust - T_fast) of air; a lost one costs a CONNECT
retry interval, 4 T_robust (`connectRetryIntervalMs`). FAST pays while its pair fails at most
(1 - T_fast/T_robust) / 2 more often than the robust pair: 17 % wideband (3.32 / 5.05 s), 18 % at 500 Hz
(6.05 / 9.5 s).
**Measured:** `tools/lowsnr_floor --fast-policy` (new): per trial, the initiator's PONG reading through
the channel (its own draw, opposite dial offset; the operator reading `fastHandshakeForFirstConnect`
compares) and the FAST and robust CONNECT decoded on ONE channel draw (paired), 60 trials per point,
peak-limited TX, 7.3 Hz, 6960 trials. Lowest reading from which every 1 dB bin meets the bound in every class:
wideband 5 dB (AWGN alone from -4 dB; ITU Good / Moderate / Poor exceed it by 13-47 % between readings 0
and 5), 500 Hz 4 dB, 500 Hz behind a 500 Hz IF filter (`LOW_IF=1250-1750`, new) ~8 dB. Bins hold 20-30
trials, so each threshold is good to ~1-2 dB.
**Kept at 6 dB:** it sits in that range and keeps ~1 dB for a link whose two directions hear different
noise (the PONG measures the reply's direction). An AWGN-only gain does not exist on air. The filtered
500 Hz case (readings 6-8 on fading, ~3 s expected loss per such call) is a second consumer of the
over-reading 500 Hz physical reading, filed under BUG-NARROW-CONNECT-PICK-SCATTER (an in-band noise
reference fixes both). The constant's comment now carries the derivation (`modem_engine.cpp:748-763`).
**Tool:** `runConnect`'s receive chain is now `receiveThroughChannel` (unchanged order and seeds), shared
with `runFastPolicy`.

## 2026-12-08: The GUI gate selects the stations' bandwidth (--bandwidth 500)

**What was broken.** `tools/gui_qso_scenario.sh --rx-filter 1250-1750` alone never connects: the stations start
wideband (each has an empty settings home), the caller keys a wideband PING, and the receiver's PING check rejects a
chirp with most of its sweep filtered out - an operator with a 500 Hz filter selects 500 Hz. The sim's selection is
`ULTRA_FORCE_WAVEFORM=OFDM_NARROW` (app.cpp), which the gate never set; 500 Hz rows ran under scripts that exported it.

**What changed.** `tools/gui_qso_scenario.sh`:
- `--bandwidth 500|2300`: 500 exports `ULTRA_FORCE_WAVEFORM=OFDM_NARROW` to both stations; `BANDWIDTH=` in summary.env.
  With no flag an exported OFDM_NARROW counts as 500, any other export as 2300.
- A conflicting export exits 2 (`--bandwidth 2300` with OFDM_NARROW exported; `--bandwidth 500` with another waveform
  exported), never resolved silently.
- An `--rx-filter` passing under 70 % of the wideband PING chirp (300-2700 Hz, src/sync/chirp_sync.hpp: 1680 Hz) without
  `--bandwidth 500` exits at once naming the flag. Measured (Windows, wideband, AWGN 20, seed 42, 4 KB; single-seed
  locators):

  | `--rx-filter` | chirp passed | result |
  |---|---|---|
  | 300-2100 | 1800 Hz (75 %) | PASS 1220 bps |
  | 300-1800 | 1500 Hz (62.5 %) | never connected (5 PINGs; an invalidated run got a PONG, then the CONNECT failed) |
  | 300-1500 | 1200 Hz (50 %) | never connected |
  | 900-2100 | 1200 Hz (50 %) | never connected |
  | 1250-1750 | 500 Hz (21 %) | never connected (13 runs) |

  The mechanism behind the narrow failures is filed as BUG-PING-SSB-FILTER-TRAINING-UNSEEN.
- `tools/monitor_qso_gate.sh` passes the flag through unchanged.

**Verification (Windows).** `--rx-filter 1250-1750` and `300-1800` alone: exit 2 with the message; `300-2100` passes
the check; `--bandwidth 700`: exit 2; the two conflicts: exit 2; `--channel awgn --snr-db 20 --file-kb 4 --rx-filter
1250-1750 --bandwidth 500 --seed 42`: RESULT=PASS, 510 bps, BANDWIDTH=500. Concurrent gate runs must use separate binary
folders (or worktrees): a run stops every station started from its own folder, before it starts and when it exits.

## 2026-12-08: ultra_tnc's session-end quiesce never blocks (BUG-TNC-QUIESCE-DEADLOCK, fixed)

**What was broken.** The quiesce locked the input-audio mutex under the protocol mutex while the feed path held the
input mutex and took the protocol mutex (the tone-ACK monitor's predicate): a deadlock at a session's end.

**What changed.** `src/tnc/input_quiesce_gate.hpp` (new); `tools/ultra_tnc.cpp`: the quiesce flips the gate,
`tick()` skips and drains under its own lock (`admitFeedLocked`). `docs/INVARIANTS.md`: INV-LOCK-ORDER-FEED-001 and
INV-STATION-TX-MAIN-THREAD-001 (the GUI's queue_tx contract, BUG-GUI-DEFERRED-TX-CROSS-THREAD).

**Verification.** CTest `TncLockOrder` (new: deadlocked before, passes after); TncScenario 7/7; full CTest.

## 2026-12-08: The ACK bench judges wrong ACKs as the sender does (`measure_ack_staircase monitor_prod`)

**Why.** The staircase sweep's 3 wrong ACKs (BUG-TONE-ACK-ERRORED-CRC-PASS) were counted under a loose bench
predicate and on bench payloads with half the mask bits set, neither what a session sends nor what its sender accepts.

**Changed.** `tools/measure_ack_staircase.cpp`: mode `monitor_prod`. Each trial's ACK is the one a receiver forms at
`span` frames in flight (a random decoded set: in-order prefix, SACK bitmap, random rung word), the monitor's
predicate is the sender's `SelectiveRepeatARQ::isToneBurstAckPlausible` with `span` frames sent, every field must
match, and a wrong ACK is classified (claims an undecoded frame / acknowledges less / wrong command only).

**Measured:** 0 wrong ACKs in 24,000 trials at the 200 ms rung's edge (AWGN -15..-13, Good -13/-12, Moderate
-12/-11, spans 1-3) and 100 ms AWGN -12: the bug drops to P3 (KNOWN_BUGS).

---

## 2026-12-08: The GUI applies station TX on the main thread (BUG-GUI-DEFERRED-TX-CROSS-THREAD, fixed)

**What was broken.** The station's `queue_tx` ran on the decode thread for a PONG (and other handshake replies), while
App's carrier-sense queue `deferred_tx_` and the TX bookkeeping are main-thread-only: the deque was pushed and popped
on two threads with no lock.

**What changed.** `src/gui/modem/main_thread_inbox.hpp` (new, `MainThreadInbox`); `src/gui/app.{hpp,cpp}`:
`applyStationTx` (apply on the main thread, else post) and `drainPostedTx` (in `render()` before
`flushDeferredTxIfReady`); the main-thread contract comment corrected.

**Verification.** CTest `StationTxThread` (new). GUI gate A/A + A/B, 4 seeds: connect time and goodput inside the
same-binary spread, 16/16 PASS.

## 2026-12-08: The GUI gate survives a failed read of a live station log (BUG-GATE-POLL-ABORT, fixed)

**What was wrong.** The gate's poll reads both stations' logs while they write them, under `set -euo pipefail`. One
counter, `count_unexpected_rate`, left its awk read unguarded: its exit 2 (cause unknown, stderr discarded) killed the
script mid-transfer and the trap stopped both stations. Two of the 63 runs of the staircase race failed so, with no
modem fault.

**Changed.** `tools/gui_qso_scenario.sh`: the read is guarded as `count_pattern`'s is (nothing counted this poll, read
again at the next), and the error is kept in `$OUT/gate_read_errors.log`.

**Verified:** `bash -n`; the stacking smoke (Good 15 dB, 21 KB) ran on it.

---

## 2026-12-08: The tone-ACK staircase re-measured on the current detector; the monitor's gate uses the in-flight floor (BUG-TONE-ACK-LOWERED-FLOOR-INERT, fixed)

**What was wrong.** (1) The monitor's decode gate compared every candidate with the widest-span floor 2.2
(`kCostasNoiseRatioFloor`), so the floor the false-ACK budget lowers with the frames in flight (1.5 at 1-2 frames, an
MC-DPSK window) never admitted an ACK. (2) The staircase's edges were measured on the detector before the per-candidate
noise reference (INV-TONE-ACK-004/008): that detector read its own ACK as noise, so the edges sat 1-4 dB high. On
AWGN the 100 ms band was empty: every reading from -4 dB down keyed the 6.8 s ACK.

**Changed.** `ToneBurstAckMonitor::passesDecodeGates` compares with the detector's floor for this pass.
`symbolMsForSNR` takes the new sweep (tools/measure_ack_staircase monitor: the production monitor, 600 trials a cell,
400 at 200 ms, 7.3 Hz CFO, 4.8 Hz search, widest-span floor), table in `tone_burst_constants.hpp`:
- AWGN 95 % edges 12 / 25 / 50 / 100 / 200 ms = -1 / -4 / -7 / -10 / -13 dB (were 0 / -4 / -6 / -6 / -10); the column
  keeps the +2 dB margin: 12 ms from +1 dB (was +2), 25 ms from -2, 50 ms from -5 (was -4), 100 ms from -8 (new), 200 ms
  below.
- Fading column by expected airtime (C = 20 s, worst of Good/Moderate): 25 ms from +2 dB (was +4), 50 ms from -2 (was
  0), 100 ms from -8 (was -4), 200 ms below. The 12 ms fading edge stays GUI-tuned (10 dB).
- MC-DPSK ACKs (AWGN column on the reading, 200 ms only where the implied channel is under the 100 ms edge): AWGN
  channels -8..-4 dB now key 100 ms (3.4 s) where they keyed 200 ms (6.8 s).
The lowered floor at span 2 gains ~1 dB at the AWGN edges (KNOWN_BUGS_FIXED). H0 campaign on the current detector
(`tools/ack_noise_h0`, 40 armed hours at +-4.8 Hz and 20 at 0 Hz, every rung scanned): CRC-passing noise decodes per armed
hour 1.2 / 0.65 / 0.28 / 0.075 / 0.025 / 0 at F >= 1.5 / 1.6 / 1.7 / 1.8 / 1.9 / 2.0 (+-4.8 Hz), against the
2026-11-22 model's 19 / 5.7 / 1.7 / 0.52 / 0.16 / 0.047: the model still bounds the detector, so the floors it
returns stay inside the 1e-5 per armed hour budget (not re-fitted).

**Found.** BUG-TONE-ACK-ERRORED-CRC-PASS (KNOWN_BUGS): 3 real 200 ms ACKs decoded with errors passed CRC-12 in the
sweep, at the rung's 50-95 % band, under the bench's loose predicate.

**Verified:** CTest ToneBurstAckPayload, ToneAckStaircase and the tone-ACK set. GUI gate (7 cases x seeds 44-46, 7.3 Hz CFO, base 01cd8520 in two trees as the A/A control, all arms concurrent): new 21/21 PASS, base 20/21 in each tree (both failures the gate script dying mid-run, BUG-GATE-POLL-ABORT, not the modem). AWGN -8 dB 1 KB 225/228/226 s against 241 in every base run, AWGN -6 dB 214/215/215 against 241 (-6 % / -11 %; at -6 dB every ACK went 100 ms where base keyed 200 ms). Fading cases inside the A/A spread (summed over the seeds, new vs the two base trees: Good 0 dB 824 vs 878/701 s, Good 3 dB 327 vs 393/346, Good 5 dB 315 vs 316/301, AWGN 2 dB 430 vs 431/495); the two slow single runs (Good 0 s45, Good 5 s46) diverged before any ACK (a PONG heard 1.2 s later; a base tree ran the same path in 186 s). AWGN 20 dB equal.

---

## 2026-12-08: The gates and the script CTests run on Windows

**What was broken.** On Windows (MSVC, Git Bash) `tools/gui_qso_scenario.sh` ran `$ROOT/build/ultra_gui` and
`python3` (MSVC puts the binaries in `build/Release`; Windows often has only `python`), and isolated the stations'
settings with `HOME` only - on Windows the GUI reads `%APPDATA%\ProjectUltra\settings.ini` and saves received files
under `%USERPROFILE%\Downloads`, so a gate run shared the operator's real settings. `tools/tnc_scenario.py` armed its
watchdog with `signal.SIGALRM`, which Windows lacks (an AttributeError at start), and looked in `build/`. CTest
`ChestNmseProvenance` ran a `.sh` as its command (BAD_COMMAND on Windows), and the TncScenario CTests were not
registered on Windows. A Windows checkout with `core.autocrlf` committed whole files with CRLF.

**What changed.** `tools/gui_qso_scenario.sh`: `uname` MINGW/MSYS/CYGWIN -> `BIN=build/Release`, `python` when there is
no `python3`, `APPDATA` / `USERPROFILE` = the run's `gui_home`, and the stations and OTASim stopped by their
executable's path (Git Bash has no `pkill` that sees Windows processes: a passed run left its GUIs running until
`--exit-after`, holding `ultra_gui.exe` against the next build); elsewhere `BIN=$ROOT/build`, `python3`, nothing exported
(unchanged). `tools/tnc_scenario.py`: `build/Release` on Windows; without SIGALRM the watchdog interrupts the main
thread and reports the same timeout. `tests/CMakeLists.txt`: on Windows `ChestNmseProvenance` runs under Git for
Windows' bash (found next to `git.exe`, never a bare `bash` that may be the WSL launcher); TncScenario CTests on every
platform. Root `.gitattributes`: `* text=auto eol=lf`, `*.bat` CRLF, binary types. `docs/BUILD_SYSTEM.md`: Windows
tests and gates.

**Verification (Windows 11, MSVC Release).** CTest: ChestNmseProvenance PASS (was BAD_COMMAND); TncScenario 7/7 PASS
with BUG-TNC-PORT-SHARED-ON-WINDOWS fixed (0/7 before it). `tools/gui_qso_scenario.sh --channel good --snr-db 20 --seed
42 --file-kb 21 --cfo-hz 7.3` from the repo, no shims: RESULT=PASS, 94 s, GOODPUT_BPS 2370, FILE_CRC_OK_COUNT 2;
the stations' settings went to the run's `gui_home\ProjectUltra`, the operator's own `settings.ini` untouched. Full
CTest: 158/158 besides the TncScenario set. `git add --renormalize .` with the new `.gitattributes`: no change.

## 2026-12-08: On Windows a TNC's ports are its own (BUG-TNC-PORT-SHARED-ON-WINDOWS, fixed)

**What was broken.** `TNCServer` listeners set `SO_REUSEADDR`, which on Windows lets a second socket bind a port in
active use: a second `ultra_tnc` on the same port started without error and the host reached either one. The
TncScenario harness's free-port retry depends on the bind failing, so its parallel runs shared ports on Windows.

**What changed.** `src/tnc/tnc_server.cpp` `applySocketOptions`: `SO_EXCLUSIVEADDRUSE` on Windows, `SO_REUSEADDR`
elsewhere (unchanged).

**Verification.** CTest `TNCServer` (two new cases: a held port refuses a second server - fails without the fix on
Windows; a restarted server rebinds at once). Real mail client: two back-to-back sessions, each with a new TNC on
8300/8302, both delivered.

## 2026-12-08: The TNC reports the session SNR to its host (BUG-TNC-SN-NEVER-POSTED, fixed)

**What was broken.** A host on `ultra_tnc` never received an `SN` line: no code called `postModemSNR` (BITRATE and
BUFFER were posted, SNR never), and `TNCSession::onModemSNR` additionally waited for `CHAT ON`, which a mail client in
P2P mode never sends. The client's session summary read "Average SNR: 0.0 dB" on every session.

**What changed.** `tools/ultra_tnc.cpp`: the `after_rx_data` hook reports `selectOperatorSNRDisplay(modem.getStats(),
true)` - the operator in-band SNR the GUI shows while connected (OFDM decode SNR, else the physical in-band reading,
MC-DPSK's data-aided) - to `TNCBridge::reportOperatorSnr` (new, `src/tnc/tnc_bridge.{hpp,cpp}`): CONNECTED only, one
post per 0.1 dB change through `snapshotEventSink()->postModemSNR`, the BITRATE path; reset at DISCONNECTED / peer
close; `getCurrentSNR_db` (the `SN` query) answers the reported value inside a session. `src/tnc/tnc_session.cpp`:
`onModemSNR` emits whenever CONNECTED (CHAT no longer gates SN). `docs/TNC_INTERFACE.md`: SN documented.

**Verification.** CTests `TNCBridge`, `TNCSession` (new cases; "CHAT OFF suppresses later SNR events" became "CHAT OFF
leaves SNR events on"). Real mail client on Windows over OTASim, AWGN, 7.3 Hz CFO, seed 42: gate kept 0.0 dB (0 SN
lines); fixed 17.2/17.8 dB at a 20 dB dial, 8.3/8.4 dB at 10 dB, transfers PASS.

## 2026-12-08: test: MonitorTraffic's one-save-at-a-time check raced its own save (CI flake)

**What was broken.** `test_monitor_traffic.cpp` `testLogFile` checked `!start(second) || !busy()`. A first save
that finished before the second `start()` let the second one in (correctly), and `busy()` then read the SECOND
save: the check failed on a fast runner (main 937d79db, push run 48096228417, Test (linux), passed on the same
SHA in run 48084365385). **Changed.** The check is now the contract itself: a second start is refused while the
first runs, and accepted only once it has finished - then the first file is already whole (read back and
compared). Deterministic whatever the write takes. No production change. **Verified:** CTest MonitorTraffic.

---

## 2026-12-08: A tone-ACK candidate is judged against its own noise, and its preamble must decide its own tones (BUG-TONE-ACK-NOISE-REF-CONTAMINATED, BUG-TONE-ACK-CROSS-RUNG-ALIAS, fixed)

**What was broken.**
1. *The noise reference read the ACK.* A candidate's floor is a ratio to the noise-only expectation of the
   Costas statistic, and that expectation was pooled over the sweep span (q25 of the span's cells, censored at
   6.9x). The ACK fills most of the monitor's tail window (34 symbols + 4800 + one symbol), so the reference
   read a real ACK early in its window 1.2-1.6x high and pushed it under the floor. No estimator that drops a
   window's strongest tone cures it: on noise the dropped tone is the largest of four (23/12 mu kept), on the
   ACK it is the lit one (3 mu kept), 1.56x by construction. Production monitor bench, AWGN 2 dB: the 12 ms
   ACK was heard 87.5 % of the time, where its payload decodes ~100 %.
2. *A slower ACK passed as a faster one.* The sweep scores a preamble by the energy at the pattern's tones
   only, so a strong signal with two of the four in place clears any noise-referenced floor. A slower ACK
   read at a faster rung is such a signal (four reads at rung T span at most two symbols of a rung >= 2T: at
   most three distinct tones), and 1 in 4096 of its reads passes the 12-bit CRC. The monitor scans every rung
   each pass, shortest first, and takes the first pass, so the alias lands while the real ACK is still on the
   air. Measured (600 trials a point): Good 25 ms 2-8 dB, 2 wrong ACKs on main and 5 with fix 1 alone - all 12
   ms reads of the 25 ms ACK, one payload (seq 7, mask 0xA5A2, decoded as seq 1) at every SNR; AWGN 100 ms -10
   dB, a 50 ms read decoded seq 26 for 24 - inside the predicate's window at 16 frames in flight, a silent
   false ACK. Fix 1 made it more frequent (the inflated reference had hidden some aliases), main has it too.

**What changed.** `src/waveform/tone_burst_ack/tone_burst_detector.cpp`:
- `candidateNoiseStatistic` (:186): each candidate's own expectation, from cells its ACK cannot occupy -
  symbol windows outside its 34 symbols (one sweep step of guard, at most 16 a side, nearest first, a
  remainder of at least half a symbol counted pro rata; in each, per subband, the strongest tone dropped and
  the other three kept, normalised by 23/12, so a single-tone neighbour such as its own VOX trigger fill costs
  those windows at most 1.56x) and its preamble's unlit tones at least 3 bins from the lit one after the
  carrier-offset residual (none at 12 ms, 6 at 25 ms, all 12 from 50 ms). Digital-silence windows are skipped.
  Prefix sums over the span and over the tail beyond it, per frequency hypothesis. Was `costasNoiseStatistic`.
- `decodeAlignedAt` (:361) sets `DecodeAlignedResult::costas_intact`: each Costas symbol, demapped like a
  payload symbol, decides on its pattern tone. `detectAndDecode` (:409) treats a CRC-passing candidate without
  it as a failed timing hypothesis (INV-TONE-ACK-008).
- `tools/measure_ack_staircase.cpp`: `monitor` mode runs the production monitor configuration over the bench
  channels (direct, monitor window, wrong payloads) and prints each wrong ACK whole.

**Why it is right.** Fix 1: cells the candidate's own ACK cannot hold are unbiased under both hypotheses (CTest
`noise_reference_ignores_the_ack`: within 7 % of the injected noise with the ACK at either end of the tail
window, 12 and 50 ms). Fix 2: the pattern is four distinct tones and a slower ACK puts at most three under the
preamble, so it fails noiseless at every offset (CTest `slower_ack_never_passes_a_faster_rung`: 0 intact
preambles in ~63k reads over every rung pair and 64 payloads, 4 of which pass the CRC); with noise only a read
flipped onto exactly the missing tone passes.

**Verified.** Production monitor bench (`measure_ack_staircase monitor`), paired seeds, 7.3 Hz, 16 in flight
(floor 2.2), main -> this change, % of ACKs heard:

| Rung | Channel, SNR | main | new |
|---|---|---|---|
| 12 ms | AWGN -2 / 0 / 2 dB | 26.5 / 67.5 / 87.5 | 88.5 / 99.5 / 100 |
| 25 ms | AWGN -4 dB | 74.0 | 96.0 |
| 50 ms | AWGN -9 / -8 dB | 16.5 / 37.5 | 73.0 / 94.0 |
| 100 ms | AWGN -10 dB (600 trials) | 63.7 | 98.8 |
| 200 ms | AWGN -16 / -14 dB | 8.3 / 51.7 | 48.3 / 93.3 |
| 12 ms | AWGN -2 dB, +-4.8 Hz search, 8 in flight | 29.0 | 90.5 |
| 12 / 25 / 50 / 100 ms | Good 6 / 0 / -4 / -8 dB | 89 / 84.5 / 72 / 68 | 97.5 / 88.5 / 82.5 / 80 |
| 12 / 25 ms | Moderate 8 / 2 dB | 93.5 / 90 | 98.5 / 94 |

Wrong ACKs: main 3 (Good 25 ms 6 and 8 dB, Good 100 ms 0 dB), new 0 in every cell (~9000 trials). The preamble
check costs ~0.2 dB at the 12 ms edge against fix 1 alone (-4/-3/-2 dB: 26/59.5/91 -> 21.5/54.5/88.5 %) and
nothing measurable elsewhere. False ACKs on noise (`tools/ack_noise_h0`, the same windows, ~25 armed hours over
the five rungs, search 0 and +-4.8 Hz): CRC-passing noise decodes at F >= 1.4 / 1.5 / 1.6: main 48 / 21 / 5,
fix 1 alone 60 / 30 / 11 (2 at >= 1.7), new 8 / 3 / 2; none at >= 1.7 on main or new. The false-ACK model of 2026-11-22 therefore
bounds the new detector at every floor, and the floors are unchanged (re-fit pending, with
BUG-TONE-ACK-LOWERED-FLOOR-INERT). CTest: the tone-ACK set (ToneBurstAckRoundTrip, ToneBurstAckMonitor,
StreamingDecoderToneBurstMonitor, ToneBurstAckWatterson, ToneAckFalseAlarm, ToneAckStaircase, ...) 11/11.
GUI gate (`gui_qso_scenario.sh`, 7.3 Hz, seeds 44-46; main 937d79db in two trees as an A/A pair against this
change, all three arms of a case at once): AWGN 2 dB 2 KB, Good 5 dB 4 KB, Good 8 dB 4 KB, AWGN -3 dB 1 KB, AWGN
20 dB 8 KB. PASS 15/15 in every arm; total elapsed main 1763 s / main 1769 s / new 1679 s (-5 %, inside the A/A
spread: single cases differ by up to 60 s between the two main arms). Tone ACKs heard of those sent: main 101/101
and 102/104, new 98/98. The detector's margin is not yet spent: the receiver still picks each ACK's rung from
the old staircase (`symbolMsForSNR`), so these cases hear every ACK on either detector; moving the staircase to
the faster rungs the new detector now carries is the follow-up that turns the margin into airtime.

---

## 2026-12-08: The encoder applies a control-bandwidth change on the thread that encodes (BUG-ENCODER-CONTROL-REBUILD-UAF, fixed)

**What was broken.** A control-bandwidth change rebuilt the encoder's control waveform on the asking thread while
another thread could be encoding with it (a PONG on the decode thread): use after free.

**What changed.** `src/gui/modem/streaming_encoder.{hpp,cpp}`: `setNarrowbandControl` records the request (atomic);
`applyPendingNarrowbandControl` rebuilds at the start of every encode entry.

**Verification.** CTest `EncoderRebuildRace` (new; its PONG case segfaulted 3/3 before, passes 5/5 after),
`EngineConcurrency`, `CallBandwidth_*`; full CTest passes.

## 2026-12-08: A receiver left RECEIVING by a lost FILE_CANCEL gets its turn back (BUG-FILE-LOST-CANCEL-RECEIVER-STUCK, fixed)

**What was broken.** With the sender's FILE_CANCEL lost and no next file, the receiver stayed RECEIVING: `isBusy()`
kept it from asking for the turn, so its own data never went (measured: a message never delivered in 120 s), and a
silent peer then dropped the link as "peer owes data".

**What changed.** `src/protocol/connection_handlers.cpp`: a TURNOVER received while RECEIVING abandons the receive
(`FileTransferController::abandonReceive`, `file_transfer.hpp`). `src/protocol/connection_data.cpp`: the ACK-piggybacked
turn request is held back only by a local SENDING file; the standalone TURN_REQUEST while RECEIVING waits for
`peerStoppedFeedingMs()` (`connection_session.cpp`: the rung's RTO plus the turn-request holdoff) of no peer DATA
(`ms_since_peer_data_`, `connection.cpp` tick, reset per DATA payload and at connect).

**Verification.** CTest `Protocol`: two new cases (recovery after a lost cancel; a live file with the receiver's
message queued sends no standalone request mid-file). Full CTest passes (ChestNmseProvenance BAD_COMMAND aside,
fixed on win/gate-windows).

## 2026-12-08: The next file after a lost FILE_CANCEL is received (BUG-FILE-LOST-CANCEL-DROPS-NEXT, fixed)

**What was broken.** A receiver ignored every FILE_START while RECEIVING and dropped other transfers' chunks (ACKed).
The sender's single FILE_CANCEL, once lost, left the receiver on the cancelled transfer: the next file was reported
sent and never received.

**What changed.** `src/protocol/file_transfer.{hpp,cpp}`: `processPayload(..., in_order)`; an in-order FILE_START of
an unfinished other transfer abandons the active receive (`abandonRxForNewerTransfer`: reported "Transfer
cancelled", recorded finished, pre-start staging kept) and opens the new one; while RECEIVING, chunks of another
transfer are staged for it instead of dropped. `src/protocol/selective_repeat_arq.{hpp,cpp}`:
`lastRxWasBelowWindowSalvage()` marks the below-window salvage's callback; `connection_handlers.cpp` passes it, so a
salvaged FILE_START never opens or switches a receive. New INV-FILE-START-ORDER-001.

**Verification.** CTests `Protocol` (new: lost FILE_CANCEL then the next file: `received_ok=1`, was 0),
`FileTransferController` (4 new cases), `SelectiveRepeat` (below-window salvage unchanged): all pass.

## 2026-12-08: A session ending inside SENDMSG / SENDFILE no longer corrupts the TNC's pending lists (BUG-TNC-PENDING-POP-AFTER-CLOSE, fixed)

**What was broken.** A refused SENDMSG / SENDFILE popped the entry it had pushed; when the session ended on the decode
thread while the call waited for the protocol mutex, the session end had already emptied the list: `pop_back()` on an
empty deque (a segfault in the new test).

**What changed.** `src/tnc/tnc_bridge.cpp`: erase the message by id if still present; pop a file entry only from a
non-empty list.

**Verification.** CTest `TNCBridge` (new case: crashed before, passes after).

## 2026-12-08: A salvaged FILE frame keeps its own flags (BUG-SALVAGE-FINAL-FLAG-LOST, fixed)

**What was broken.** The ARQ's era-change salvage (epoch adoption, rate-change abort) delivered buffered FILE frames
with the triggering frame's MORE_FRAG/FINAL; a buffered FINAL chunk went up as MORE_FRAG and a compressed file, its
FINAL resend arriving fully covered, never finalized.

**What changed.** `src/protocol/selective_repeat_arq.{hpp,cpp}`: `deliverSalvagedSlot` (both salvage sites) delivers
each slot under its own flags and restores the handled frame's after. `src/protocol/file_transfer.cpp`: a covered
FINAL chunk runs the finalize check.

**Verification.** CTests `SelectiveRepeat`, `FileTransferController` (one new case each, both failed before). GUI A/B
(Windows, 6 pairs, compressible 40 KB, Moderate 15 / Good 10 dB): 12/12 PASS, goodput within -1.4..+5.4 %.

## 2026-12-08: A failed OFDM frame leaves the CFO tracker as it found it (BUG-FAILED-FRAME-CFO-LATCH, fixed)

**What was broken.** A connected OFDM frame feeds its pilots' CFO to the tracker (`feedBackOfdmPilotCfo`: the
LTS-corrected `estimatedCFO()`, clamped to a 2 Hz step) before its CRC is known, and a lone frame that then failed
kept that walk: the next frame was acquired and demodulated at it. The burst path reconciles the tracker with the
decode outcome (`applyBurstDecodeOutcome`: a 0/N group rolls back); the lone-frame path did not. At low SNR the walk
is mostly noise: in the TNC logs (true CFO known) every LTS correction that passed the significance test on AWGN 3 /
Good 5 / Good 10 dB - 9 of 9 - moved the CFO 2-6 Hz away from the truth (|z| 3-5.5); on Moderate/Poor 581
corrections read real chirp phantoms (rms z 1.0, none worse). TNC A/B tsw24 base arm, Good 5 dB idle_turns seed 45:
ALPHA's CW0 peek of a frame read an LTS residual of -6.35 Hz (coherence 0.47, sigma 1.44 Hz) on the -7.3 Hz link and
walked the tracker -6.80 -> -8.80 Hz; the frame failed, the next walked it to -10.80, and 7 later frames were
acquired there until 59.6 s.

**What changed.** `StreamingDecoder::noteFrameCfoWalkStart` (streaming_ofdm_decode.cpp:2979, called at :467 before
each pilot feedback) snapshots the tracker once per frame, keyed on its sync position (a CW0 peek and its escalated
decode are one frame); `undoFailedFrameCfoWalk` (:2993, called at :492 after every retry, the pilot-slope one
included) restores its value and established flag (`CFOTracker::restoreWalk`, cfo_tracker.hpp:291) when a connected
OFDM frame failed, logged `CFO walk undone: frame failed, tracker X -> Y Hz (as it found it)`. A decoded frame keeps
its walk; the certificate, session reference and chirp pool are untouched (the feedback does not set them). A new
sync (streaming_sync_acquisition.cpp:1352) and `reset()` (streaming_decoder.cpp:1696) drop the snapshot.

**Verification.** CTest `StreamingConfig` `test_failed_frame_leaves_cfo_tracker_as_found` (a lone QPSK R1/4 frame,
9.7 Hz held on a 7.3 Hz link, AWGN 20 dB: intact it decodes and keeps its walk below 8.7 Hz; with its second half
spliced from another frame it fails and the tracker reads 9.7 Hz - 7.7 Hz before the fix); 165/165 CTests; replay
corpus IDENTICAL. TNC A/B tsw24 (seeds 44/45, 5 channels x 9 scenarios, 90 runs per arm against ce124fc5): 90/90
PASS both, totals 12 592 -> 12 551 s (-0.3 %; AWGN 3 -3.3 %, Good 5 +2.8 %, Good 10 +0.1 %, Moderate 15 +0.7 %,
Poor 15 -1.9 %). Tracker > 1 Hz off the truth: 1 -> 0 episodes (the base arm's is the one above; the new arm's
noise drew no such reading, so the pair is not matched - the CTest proves the mechanism). 5 walks undone, all BRAVO
at Poor 15 dB, where the handshake chirp read a ~12 Hz phantom on the 7.3 Hz link: the undo restored it and the next
frame's LTS stage corrected it again (demodulated at 7.39 Hz, decoded) - neutral there. No walk was undone at Good
5 dB, so its +2.8 % is run spread.

## 2026-12-08: A failed OFDM frame is retried at its pilots' CFO reading (BUG-FAILED-FRAME-CFO-LATCH, partly)

**What was broken.** TNC `short`, AWGN 3 dB, seed 45 (tsw22): BRAVO's chirp read the link's 7.30 Hz; one 2-symbol
LTS pair (-4.81 Hz, coherence 0.50, 3.5 sigma) corrected that uncertified prior to 3.42 Hz; the frame's pilots then
read +4.22 +- 0.23 Hz over it (7.64 Hz), but nothing asks the pilots: a data frame's feedback stores the
LTS-corrected value (`feedBackOfdmPilotCfo`), clamped to 5.30 Hz. The frame failed, and so did seven resends at 5.30
Hz - 66 s silent until the follow crossed to MC-DPSK (+160 s). At low SNR the LTS pair (sigma ~1.3 Hz) neither reads
nor steps a 2 Hz error, and a 2 Hz error fails QPSK R1/4: measure_ack_fer data4_full, 60 frames, 5.3 Hz held on a
7.3 Hz link decoded 0 (AWGN 2 dB), 3 (3 dB), 38 (4 dB) certified - 52, 57, 60 at 7.3 Hz.

**What changed.** A failed lone OFDM data frame with no LTS step hypothesis takes its pilots' reading as one:
`StreamingDecoder::frameCpeCfoHypothesisHz` (streaming_ofdm_decode.cpp) = the CFO it ran at plus its common-phase
slope (cpe_cfo.hpp), when the slope is significant at the LTS stage's level and at least as fine as the LTS pair
(`cpe_cfo::certifies`). `recoverFrameAtCfoStep` demodulates it once more there with the LTS stage held
(`cfo_prior_held_for_redemod_` -> `setCfoPriorCertified(true)` for that pass: the coarser pair would move the value
straight back), and only a CRC pass adopts the step (`adoptCrcProvenCfoStep`, logged "... its own pilot phase slope
reading ..."); a failed retry changes nothing (INV-CFO-007). The control-first frame and burst members keep their
LTS-step sites. Still open (KNOWN_BUGS): a frame whose retry fails leaves its pilot walk in the tracker, and the
weak-LLR false-lock screen drops a frame demodulated at a wrong CFO before any retry.

**Verification.** 165/165 CTests (`StreamingConfig` `test_failed_frame_retried_at_its_pilot_cfo_reading`: 12 lone
frames at AWGN 3 dB, 5.3 Hz held on 7.3: 7 decode certified and uncertified, each adopted step leaves the tracker at
the link's CFO; the right CFO held: 12/12, no retry). measure_ack_fer data4_full, 60 frames, 5.3 Hz held on 7.3
Hz, certified / uncertified: AWGN 2 dB 0 -> 20 / 3 -> 25, 3 dB 3 -> 42 / 8 -> 45, 4 dB 38 -> 60 / 40 -> 60; the right
CFO held unchanged (16, 52, 57, 60), 0 retries. Replay corpus IDENTICAL (two retries on failed frames, no step).
TNC A/B (tsw23, seeds 44/45, 90 runs per arm against 589bd262): 90/90 PASS both, totals 12 577 -> 12 496 s (-0.6 %),
Moderate 15 -3.1 %. 112 retries, 7 adopted - every one at Moderate 15 dB, where BRAVO held the handshake chirp's
9.70 Hz phantom on the 7.3 Hz link and each adoption moved it to 6.94-8.94 Hz; 105 failed their CRC and changed
nothing (Good 5 dB pilot slopes read 1.6-4.2 Hz of fading wander). One wrong-CFO episode per arm, both from the
still-open feedback link.

## 2026-12-08: A close's ACK is read from the frame, never its seq alone (BUG-TEARDOWN-ACK-SEQ-ONLY)

**What was broken (latent).** A selective ACK's seq is its cumulative base, 0xFFFF while the receiver has nothing
in order - the same header as the DISCONNECT's ACK. Six station-side checks went by the header alone: the closer
took any ACK at `DISCONNECT_SEQ` as "Disconnect complete", the teardown quarantine let one in and out, and the TX
classification (`ModemEngine::classifyTxFrame`, `StationCore` / `ProtocolEngine` `isDisconnectTeardownControlFrame`,
`expectsFullOFDMAnchorAfterTx`) treated a SACK at base 0xFFFF as a teardown frame. Unreachable on the air today:
every front end wires the tone ACK, so no SACK leaves as a control frame (tsw19: 436 tone ACKs, 0 control SACKs).

**What changed.** `v2::isDisconnectTeardownFrame` (frame_v2.cpp): the DISCONNECT at the sentinel, or an ACK there
that `v2::isDisconnectAck` passes (payload all zero, as `makeAck` builds it - the monitor's test since 2026-12-08).
The closer's check reads `isDisconnectAck` (connection_arq.cpp); the quarantine (`isAllowedDisconnectTeardownRx`
now takes the frame), `isDisconnectTeardownWireFrame`, `classifyTxFrame`, both `isDisconnectTeardownControlFrame`
and the full-anchor expectation call the helper.

**Verification.** 165/165 CTests (`ConnectionAdaptive` 1039/1039 with `test_sack_at_sentinel_base_is_not_the_close_ack`:
a SACK at base 0xFFFF neither completes a close nor passes the quarantine either way; the close's ACK does); replay
corpus IDENTICAL. TNC A/B (tsw22, seeds 44/45, the 5-channel x 9-scenario matrix, 90 runs per arm against 45e123b0):
90/90 PASS both; closes identical (100 "Disconnect acknowledged", 100 "Disconnect complete", 0 teardown drops each);
totals 12 392 -> 12 583 s (+1.5 %), all of it one run (`short`, AWGN 3 dB, seed 45, +160 s) that stalled mid-session
on a CFO latched from a failed frame (BUG-FAILED-FRAME-CFO-LATCH), no close frame involved; without it -0.0 %.

## 2026-12-08: A light TURN_REQUEST retries on its own exchange's round trip (3.9 s, not 8.4 s)

**What was broken.** A first-try TURN_REQUEST on wideband OFDM rides the light preamble (0.21 s, since 2026-11-30)
and so does its TURNOVER, but its retry waited `turnRequestRetransmitMs()` (8.4 s): two FULL-anchor tokens plus two
2.5 s chirp-search windows - a connected wideband receiver finds a frame by its structure within ~0.46 s and has
no chirp window to wait out. At ITU Good 5 dB two first requests in three die in a fade
(BUG-TURN-TOKEN-LOST-IN-FADES), and each waited the full 8.4 s before its robust retry: a lost first request cost
18.7 s (TNC sweep 19: 95 of 96 answered first requests had their TURNOVER within 2.9 s).

**What changed.** `Connection::lightTurnRequestRetransmitMs()` (connection_session.cpp) prices the exchange that
happens: the request on the air (lead-in, light token, tail) and found within two structure windows
(`connection_policy::wideOFDMStructureWindowMs()`, connection_policy_timing.hpp: the live acquisition span - control
template + one symbol + the 9600-sample backtrack + the RMS probe, 461 ms), this station's transmit release (the
peer waits it out, INV-TX-RELEASE-001), and the TURNOVER priced with the full anchor (a reassert carries one) and
found the same way: 3.9 s PTT, 4.4 s with a 500 ms VOX. `sendTurnRequestIfNeeded` arms it for a first request that
goes light (`turn_request_light_`), and the retry's peer-silence test (R3: retry on the robust waveform when the
peer has been silent for the retry interval) reads the same interval; a full-anchor, robust, narrowband or MC-DPSK
request keeps `turnRequestRetransmitMs()`. Never sooner than the answer could arrive
(BUG-TURN-REQUEST-RETRANSMIT-RACE): the retry interval holds the slowest TURNOVER the sweep saw with a margin.
The full-anchor formula's holdoff term is not needed: a retry is gated on the holdoff itself, re-armed by the
peer's DATA (connection_data.cpp `sendTurnRequestIfNeeded`).

**Verification.** 165/165 CTests (`WaveformFollow` 249/249: the light retry against the full one, the VOX release
term, a lost light request retried robust at the light interval; `FrameStructureDetector`: the policy window
covers the live acquisition span, 22128 vs 21800 samples); replay corpus IDENTICAL. TNC sweep A/B (tsw21, 266 runs
per arm, every run PASS in both): time from TURN_REQUEST to TURNOVER 2151 -> 1839 s (-14.5 %); a lost first
request 18.7 -> 14.2 s (PTT), 19.0 -> 15.1 s (VOX); Good 5 dB 487 -> 411 s and 613 -> 569 s (seeds 44/45, 46-49),
Poor 15 124 -> 83 s, Good 10 even and better (125 -> 126, 204 -> 162). Retries 78 -> 72, reasserted TURNOVERs 39 ->
32: no retransmit race. Run totals 19 889 -> 19 939 s (+0.3 %, noise: matrix -1.7 %, seeds 46-49 +0.5 %, VOX
+16.6 % on 12 runs - one Good 5 dB pingpong run +169 s, which crossed to MC-DPSK on a different fade after its
first turn came 4 s sooner; the same seed without VOX ran 195 s faster).

## 2026-12-08: A log label is never a receive address (BUG-LOG-LABEL-ADDRESS-FILTER); the monitor's receivers log as rx<id>; the Good 5 dB interception case closed

**What was broken.** `ModemEngine::deliverFrame` fell back to the modem's LOG LABEL as its receive address filter
when no callsign was set: labelling the monitor's receivers to tell their logs apart (all were "[MODEM]") dropped
every frame not addressed to the label (the Good 5 dB monitor replay: 17 -> 14 DATA frames). The GUI relied on the
fallback (it set the modem's label to the callsign and never its callsign).

**What changed.** `deliverFrame` filters on the callsign set by `setLocalCallsign` only (modem_rx_decode.cpp); the
GUI sets the modem's callsign beside its label (app.cpp, at start and on a callsign change). `MonitorStation`
receivers log as `rx<id>` (their decoders `rx<id>`, `rx<id>/listen`). BUG-MONITOR-INTERCEPT-GOOD5-COPY closed with
its diagnosis: through the same monitor, the run's audio at BRAVO copies the file whole (`crc-ok 2435/2435`), the
monitor's own audio 671/2435 - ALPHA's OFDM groups reached the monitor 1.5-5 dB weaker over its noise than BRAVO
(independent ITU Good fades), and a listener has no ARQ.

**Verification.** 165/165 CTests; replay corpus IDENTICAL; the Good 5 dB replays (BRAVO's audio 17 DATA, crc-ok;
the monitor's 5, incomplete) unchanged by the labels; GUI three-station smoke; TNC monitor scenarios.

---

## 2026-12-08: CTest MonitorStation and CallBandwidth run one part per process (the sanitizer job timed out)

**What was broken.** CI run 47986539358 (e38b8939) failed on Sanitizer (linux) alone: `MonitorStation` hit its
1200 s guard (300 s x 4, the sanitizer scaling in tests/CMakeLists.txt). It was not a hang: the run before took
1121 s on that job, and this runner was ~35 % slower across the board (StreamingMCDPSK 1598 -> 2139 s, FadingIndex
995 -> 1389 s, CloseGracePing 902 -> 1233 s). `CallBandwidth` ran 716 -> 981 s against the same 1200 s guard.

**What changed.** `test_monitor_station [level] [test]` and `test_call_bandwidth [part]` (audio, gain, session,
station, retry) run one test or part; a name that matches none exits 2 instead of passing on zero checks. CTest
registers one test per part (`MonitorStation_<test>`, `CallBandwidth_<part>`, each TIMEOUT 300 as before), so each
stays far inside its guard and the parts run in parallel. Same checks, same log level (INFO, the default); the
sanitizer job keeps running the monitor's off-air code.

**Verification.** All 15 parts PASS locally (Release: the largest, CallBandwidth_retry 7.7 s and MonitorStation_join
5.9 s, against the whole files' 19 s and ~15 s); an unknown name exits 2; the CI sanitizer job on this commit.

---

## 2026-12-08: The monitor ends a session on the close's ACK when it missed the DISCONNECT; `v2::isDisconnectAck`

**What was broken.** A monitor that missed a DISCONNECT (one frame on its own faded path; a listener has no ARQ) kept
the session open until the link-loss bound although it heard the close being acknowledged: `SessionFollower::onFrame`
ended a session on an ACK at `DISCONNECT_SEQ` only after it had heard the DISCONNECT (`tnc_scenario.py --scenario
monitor_late --channel good --snr-db 10 --seed 43`: 120 s timeout waiting for `MONITOR END`;
BUG-MONITOR-MISSED-DISCONNECT-NO-END). Fixing it showed the seq alone cannot name the close's ACK: a selective ACK
carries its cumulative base `rx_base - 1`, 0xFFFF while its receiver has nothing in order in the epoch
(`SelectiveRepeatARQ::sendSack`), and the ARQ's 16-bit sequence wraps through it - the comment on `DISCONNECT_SEQ`
("won't collide with ARQ 0-based seqs") was wrong.

**What changed.** `v2::isDisconnectAck` (frame_v2.hpp/.cpp): an ACK at `DISCONNECT_SEQ` with `makeAck`'s all-zero
payload; a SACK echoes its base in payload bytes 0-1 (`NackPayload::frame_seq`), so a SACK at base 0xFFFF is never
one. The monitor's heard frame carries it (`SessionFollower::Heard::disconnect_ack`, set in
`MonitorStation::handleReport`), and both of the follower's close paths read it: after a heard DISCONNECT (as before,
now immune to a SACK at 0xFFFF) and, new, without one - the close's ACK between the session's two stations ends the
session (`DISCONNECT acknowledged (the DISCONNECT itself not heard)`). `DISCONNECT_SEQ`'s comment corrected. The
stations' own teardown still reads the seq alone in six places: BUG-TEARDOWN-ACK-SEQ-ONLY (P4, latent - a station
sends control SACKs only without a tone-ACK transmitter, and StationCore always wires one).

**Verification.** CTest MonitorStation (follower: a SACK at base 0xFFFF ends no session, closing or not; the close's
ACK from either station ends an unclosed one; not to a third station. seq: `isDisconnectAck` true for `makeAck` at
the sentinel and off the wire, false for SACKs at base 0xFFFF with an empty bitmap, a hole, an epoch echo, a data
ACK, the DISCONNECT). TNC `monitor_late` Good 10 seeds 43 (was FAIL, now `MONITOR END ... DISCONNECT acknowledged (the
DISCONNECT itself not heard)` at 44 s) / 42 / 44 / 45, AWGN 10 seed 46, `monitor` AWGN 10 s42 + Good 10 s44: PASS;
GUI late-join smoke PASS; replay corpus IDENTICAL; 152/152 CTests (before the SACK refinement, which the CTests and
the follow-up proof cover).

---

## 2026-12-08: The monitor shows a joined direction's first message (INV-MONITOR-TEXT-001); remembered callsigns (INV-CALLBOOK-001)

**What was broken.** (1) A monitor that joined a session mid-QSO lost the first message of each direction: a
direction not heard from an object boundary is out of step (a fragment's first byte may be content), and
`MonitorTraffic` waited for the end of an object before trusting a payload type - so the first message each station
sent after the monitor tuned in was never shown (`tnc_scenario.py --scenario monitor_late`: the BRAVO reply, the
first of three messages sent after MONITOR ON, missing; documented as a limitation in docs/TNC_INTERFACE.md). (2)
A monitor that tuned in after the handshake showed every station as `0x` and its 24-bit hash - compact DATA and
control frames carry hashes only - even stations it, or its own station, had heard name themselves many times.

**What changed.**
- `src/gui/modem/monitor_traffic.{hpp,cpp}`: out of step, a delivered DATA frame whose payload reads
  `{TEXT_MESSAGE_OBJECT, id != 0}` starts a text object provisionally (`Direction::provisional`, `deliver`); it is
  reassembled as any other and shown only if the whole object is still a text object, its text passes
  `plausibleText` (strict UTF-8 via `display_safe_detail::decodeUtf8`; no C0 but TAB / LF / CR, no DEL, no C1)
  and its id was not delivered (`completeObject`). Cut short - a skipped seq (`skipTo`), a frame of another move
  era or a binary frame (`deliver`, `dropProvisional`; never resumed), `kMaxObjectBytes` - or failing, it is
  dropped unseen and the direction stays out of step until the next object end. A FILE_START inside it is not
  trusted. Why 0x04 at a fragment start is evidence (in a text object it would be the sender's EOT control) and
  the residual case: INV-MONITOR-TEXT-001.
- `src/gui/modem/callbook.{hpp,cpp}` (new): `Callbook` - learns a callsign only in the callsign alphabet (3..9
  characters) and only if `hashCallsign(call)` is the address it came with; `nameFor(hash)` is "" for a hash two
  callsigns share; the file `CALLSIGN YYYY-MM-DDTHH:MM:SSZ` per line, read back strictly (512 KiB, 4096 entries,
  the hash recomputed, the least recently heard evicted), saved whole by temp + rename after merging what the
  file holds; `CallbookWriter` saves off the caller's thread (the GUI's render loop and the TNC tick feed the
  receiver). Callers learn: `MonitorStation` (a heard CONNECT / CONNECT_ACK / CONNECT_NAK) and the station's own
  sessions - `Connection::setSessionCallsignsCallback` (fired at CONNECTED with the station's callsign and the
  peer's as its handshake frame named it, with that frame's src hash; `ProtocolEngine` passthrough) wired in
  `StationCore::install` from `StationFrontend::callbook`, so the GUI and the TNC learn by one code path.
- Shown as remembered, never as heard: `MonitorStation::nameOf` returns `~CALL` for a hash no handshake named since
  the monitor started; GUI Monitor window: dimmed, tooltip "remembered from an earlier session (matched by its
  24-bit address hash)" (log, sessions, files, stations), a remembered name gives way to a heard one, the saved log
  explains `~`; TNC `MONITOR` lines: `0x<hash>~<callsign>` (`tnc_monitor.cpp` `station`; docs/TNC_INTERFACE.md).
- TNC `MONITOR IDENT`: a placeholder (`?N`) is the monitor's own token, written as it is (`monitorPlaceholder`;
  it was escaped as a callsign, `\x3F1`); anything else after `?` is still escaped.
- Front ends: GUI `callbook.txt` beside settings.ini (loaded at start, written after learning, flushed at exit);
  `ultra_tnc --callbook PATH|none` / `callbook =` (default the per-user `ultra_tnc` config directory);
  `ultra prx --monitor --callbook FILE` (read only). Logs give a count, never the path; `ultra_report` bundles a
  fixed file list without it. Hermetic tests: `tnc_scenario.py`, `gui_tnc_scenario.py` and CTest
  `UltraTncSimAudio` give each TNC its own callbook file.

**Verification.** Release build, 0 errors, no new compiler warning; full CTest 152/152 (513 s), incl. the new
`Callbook` (hash-match learning, ambiguity, 16 hostile lines - controls, ANSI and bidi escapes, overlong, wrong
format, bad dates - 4 accepted / 12 rejected, a 100 000-line file read to its 512 KiB bound (19 418 lines, 4096
kept, 11.5 ms), round trip, eviction, the save merge) and the provisional cases in `MonitorTraffic` (first-fragment
start shown whole and once, middle start never, 0x04-led fragment + controls / binary block not shown, the residual
documented, delivered id not repeated, skipped seq and epoch change drop it, id 0 starts nothing). Replay corpus vs
the pre-change reference: IDENTICAL (32 bundles: the decode path is untouched). `tnc_scenario.py --scenario
monitor_late --channel good --snr-db 10` on 3ed82266 vs this change: seed 44 messages after the join 1 -> 3 (the
first, BRAVO's reply, at 23.2 -> 8.2 s), seed 42 1 -> 3 (22.1 -> 7.5 s), seed 43 1 -> 3, but FAILS on both builds
(the monitor misses the DISCONNECT: BUG-MONITOR-MISSED-DISCONNECT-NO-END); `monitor` and `monitor_file` (AWGN 10,
seed 42) PASS. GUI late monitor (`--monitor` station tuned in 35 s after two stations connected, AWGN 15): with the
stations' callbook (three GUI stations on one HOME share it: the two stations learned themselves at CONNECTED)
CHARLIE showed `~ALPHA` / `~BRAVO` dimmed from the IDENT on, twice; with a HOME of its own and no callbook it showed
`0x536C71` / `0x8EE7AD` and wrote no callbook (it heard no handshake); BRAVO's reply - the first message of its
direction after the join - shown as a message in all three runs.

## 2026-12-07: The monitor intercepts files (INV-MONITOR-INTERCEPT-001); one hardened off-air receive for the station and the monitor (INV-OFFAIR-001)

**What was missing.** The monitor showed a file it heard as a name and a count of bytes and threw the bytes
away. The operator asked to "intercept a text file": amateur traffic is sent in the clear by rule and listening
is ordinary practice, so a listener should be able to rebuild the file, check it against the sender's CRC32,
read it and keep it. The operator then asked that "nothing funky happens when we get these files": anyone can
transmit, a callsign can be forged, and the CRC32 proves integrity, not who sent it. The review found the
station's own receive weaker than the monitor's first draft (BUG-STATION-RX-FILENAME-WEAK,
BUG-STATION-RX-DECOMPRESS-CAP) and off-air text printed raw everywhere (BUG-OFFAIR-TEXT-DISPLAY-INJECTION).

**Interception.**
- `src/gui/modem/monitor_traffic.{hpp,cpp}`: a transfer whose FILE_START was heard keeps its chunks
  (offset-addressed disjoint blocks, an in-order chunk grown in place; staged ahead of FILE_START within the
  station's 256 KiB, `FileTransferController::MAX_PRESTART_STAGE_BYTES`, now public, one staged transfer a
  direction as at the station). Complete by the station's own rule (`checkAndFinalizeReceive`): every byte of the
  size, or, compressed, up to the last chunk's end. Then inflated to at most the declared size and kept only if
  it is that size with the sender's CRC32. One final report per transfer: `MonitorEvent::FileState` Verified
  (shown "complete, CRC OK"; the bytes ride `file_data`, a `shared_ptr`), Failed (the CRC, the size or the
  inflate, and why), Incomplete (bytes heard / size, holes, why: the session ended, a new session of the pair, the
  sender's next FILE_START, or the 64 MiB bound across transfers in progress, least recently heard first). A
  direction's close flushes the SR-ARQ data slots held behind a missed frame into the file first. `closeAll` ends
  everything (prx at the recording's end).
- `src/protocol/file_transfer.{hpp,cpp}`: `protocol::fileCrc32` - the one CRC32 the sender, the station and the
  monitor share (CTest checks the IEEE check value 0xCBF43926).
- `src/gui/modem/monitor_files.{hpp,cpp}` (new): `interceptedFileName` = `<UTC>_<FROM>-<TO>_<name>` (the name
  through the shared sanitizer below), `writeInterceptedFile` (the shared writer), `MonitorFileSaver` (writes on a
  thread of its own: the render loop and the TNC tick never wait on the disk), `looksLikeText` (strict UTF-8,
  controls only tab / LF / CR / FF) and `textPreview` (escaped, lines cut at 1024 bytes) for View.
- GUI Monitor window (`monitor_window.{hpp,cpp}`): a Files table (UTC, from -> to, name, size, heard %, state;
  Save / View); "complete, CRC OK" carries the tooltip "integrity only: the sender is not authenticated;
  callsigns can be faked"; script and executable types are flagged `[executable]`; Save writes to
  `<receive dir>/monitor/`; View shows the first 64 KiB of a text file as escaped plain text in a read-only child
  window (no View for a file that is not text); "Auto-save intercepted files" (OFF by default,
  `AppSettings::monitor_auto_save_files`, `[FileTransfer] monitor_auto_save`), at most 64 MiB an hour; at most
  256 files and 64 MiB of CRC-OK bytes kept in memory (oldest released first). Dev flag
  `ultra_gui --monitor-auto-view` opens View on the first CRC-OK text file (screenshot proofs).
- TNC: `MONITOR FILE` lines carry the state (`receiving heard=N/M holes=H size=S`, `complete crc=ok|fail
  size=S`, `incomplete heard=N/M holes=H size=S`); `MONITOR SAVE <dir>|OFF` (opt-in, any time;
  `ModemAdapter::setMonitorSaveDirectory`, cleared on a new host connection) writes CRC-OK files (64 MiB an hour)
  and reports `MONITOR SAVED` / `MONITOR SAVEFAIL`; console `/monitor save DIR|off`. Never another station's bytes
  on the data port. docs/TNC_INTERFACE.md.
- `ultra prx --monitor [--save-files DIR]`: one `intercept crc-ok|crc-fail|incomplete from= to= heard= holes=
  size= saved= <name>` line per final state; CRC-OK files written to DIR.
- Gates: `gui_qso_scenario.sh --file-path PATH` sends a real file (exclusive with `--file-kb`; default payload
  unchanged; `summary.env` `PAYLOAD_PATH`); `monitor_qso_gate.sh` runs prx with `--save-files` and compares the
  intercepted file's sha256 with the sent one (`MONITOR_INTERCEPT_*` in its env). `tools/tnc_scenario.py`
  `monitor_file`: a TNC monitor reports `complete crc=ok` and saves the sender's exact bytes (CTest
  `TncScenarioMonitor` runs `monitor,monitor_file`).

**Hardening (INV-OFFAIR-001), one implementation for the station (GUI and TNC) and the monitor.**
- Bounds: a transfer is at most `kFileTransferMaxBytes` (16 MiB - 1: the 24-bit size field, the protocol's own
  limit; a larger declared size is refused, unreachable with today's field). A compressed file inflates to at most
  its declared size (`Compression::decompress` grows its buffer to the cap and stops: a deflate bomb fails, its
  buffer never larger; the station used to allow twice the size) and must be exactly that size. The station drops
  bytes at or past the declared size and holds chunks ahead of a gap to the size + 256 KiB (`rxHeldBytes`); the
  monitor fails a compressed stream that runs past its declared size before inflating (`compressedOverrun`).
- Names: `src/protocol/off_air_file.{hpp,cpp}` (new) `sanitizeOffAirFileName` - the basename, an ASCII allowlist
  `[A-Za-z0-9._ -]` (every other character, tabs / bidi / zero-width / C1 / DEL / invalid UTF-8 / `<>"|?*` included,
  one `_`), dot and space runs collapsed (padding cannot hide an extension; the sender's `photo test.jpg` keeps its
  space), no leading dot, dash or space, no trailing dot or space, Windows device names with any
  extension prefixed `_`, 100 bytes keeping an extension of up to 16. Replaces the station's
  `sanitizeReceivedFilename` / `uniqueReceivePath` and the monitor's draft.
- Writes: `writeOffAirFile` - exclusive create (O_EXCL; Windows `_O_EXCL`), `_1`..`_1000` before the extension
  (never an overwrite, no check-then-open race), mode 0644, quarantined (macOS `com.apple.quarantine` xattr;
  Windows `:Zone.Identifier` ZoneId=3); used by the station's receive, the TNC's move into its receive directory
  (was `exists()` + `rename`) and the monitor's saves. Nothing in the program opens a received file;
  `executableFileType` flags script / executable types (the station's receive log and GUI line, the Files table).
- Auto-save budget: `OffAirSaveBudget`, `kOffAirAutoSaveBytesPerHour` = 64 MiB (HF's fastest rung carries ~3.2 MB an
  hour: a monitor hearing every session on a band stays far below it; only a flood of forged traffic meets it).
- Display: `include/ultra/display_safe.hpp` (new) - `displaySafe` (one line), `displaySafeText` (line breaks
  kept), `displaySafeCallsign` (A-Z 0-9 / - only): C0, DEL and bytes that are not strict UTF-8 -> `\xNN`; C1, bidi,
  zero-width and other format characters, U+2028/2029 -> `\uXXXX`. Every sink of off-air text goes through it:
  the logger `ultra::log` (every LOG_* line; plain ASCII as is), GUI `guiLog`, the Message Log
  (`appendRxLogLineNow`), the chat sender, "Connected to", the TX-status peer, the incoming-call prompt and log
  (`Connection::callDisplayName`), the modem's frame status line (`modem_rx_decode.cpp`), the TNC's notices and
  MONITOR lines, `CONNECTED` / `INCOMING` / `CANCELINCOMING` / `MSG RECEIVED`, the `ultra_tnc` console, `ultra prx`,
  the monitor's names, summaries and View, diagnostics `jsonEscape` (`\u` escapes, U+FFFD for invalid bytes; the
  session summary keeps `\u` as written). The wire, the address hashes, the delivered message bytes and the TNC's
  data port are unchanged. Merged on the mid-QSO join: a TNC MONITOR line keeps the monitor's own placeholder
  names (`?N`, INV-MONITOR-SEED-001) as they are (`monitorPlaceholder`, `tnc_monitor.cpp`); every other name in
  the callsign alphabet (CTest `TNCSession` "MONITOR lines" caught the escaped `\x3F1`).
- Wording: "CRC OK" / `crc=ok` / `crc-ok` everywhere a file's check is reported, never "verified".
- Tests: CTest `OffAirSafety` (new: 46 hostile names, 2000 random names, display escapes of every class,
  idempotence, callsign forgery as one token, JSON, executable types, the writer's exclusive create / suffix / mode
  bits / macOS quarantine xattr, the budget); `OffAirFileFuzz` (new, deterministic, ~0.3 s, not labelled slow:
  truncated FILE_START, size 0 and 0xFFFFFFFF, FILE_DATA before FILE_START, overlapping / out-of-range / huge
  offsets, a final chunk past the size, deflate bombs declared 20000 bytes and 16 MiB - 1, corrupt deflate,
  20000 random payloads through `FileTransferController` with 232 complete files under hostile names, 30000 random
  frames through `MonitorTraffic`: no crash, held bytes bounded throughout, every file safe-named and
  quarantined); `MonitorTraffic` (a bomb past its declared size fails before inflating; preview escapes);
  `TNCSession` (a CR / LF, ESC or bidi override in a MONITOR line is escaped, one line). A libFuzzer target was not
  added: the local toolchain ships no libFuzzer runtime to verify one with.

**Measured.**
- Build: 0 errors, no new warnings. Full CTest 150 tests: 149 passed on the proof run; the one failure was this
  change's own `tnc_scenario.py monitor_file` check expecting the old underscore rule (`field_notes.txt`; the
  sender's `field notes.txt` now keeps its space), fixed, and `TncScenarioMonitor` re-run: PASS.
  `TncScenarioExtensions` (`SENDFILE "photo test.bin"`) PASS.
- Replay corpus vs the pre-change fingerprints: IDENTICAL (every bundle decodes to the same frames and tone-ACK
  detections).
- `tools/tnc_scenario.py`, AWGN 10 dB, seed 42: `monitor` PASS, `short` PASS, `monitor_file` PASS
  (`complete crc=ok`, saved bytes exact), `short,bulk_then_short` PASS.
- GUI gate `gui_qso_scenario.sh --channel awgn --snr-db 20 --seed 42 --file-kb 8`: PASS, FILE_CRC_OK_COUNT=2 (the
  two log patterns of the one file), 16QAM R2/3, 2570 bps; BRAVO's file mode 0644 with the quarantine xattr.
- Interception gate (`monitor_qso_gate.sh`: two GUI stations + `ultra prx --monitor --save-files` on the third
  path; seeds 42 and 44, CFO 7.3 Hz; a 5345-byte text file, 886 bytes at -3 dB, 4 KB random binary):

  | Case | Seed | Transfer | Monitor | Heard on air | Holes | Exact (sha256) |
  |---|---|---|---|---|---|---|
  | wideband AWGN 20 | 42 / 44 | PASS 2330 / 2330 bps | crc-ok / crc-ok | 2435/2435 | 0 | yes / yes |
  | wideband Good 10 | 42 / 44 | PASS 1500 / 1760 bps | crc-ok / crc-ok | 2435/2435 | 0 | yes / yes |
  | wideband Moderate 15 | 42 / 44 | PASS 2170 / 2280 bps | crc-ok / crc-ok | 2435/2435 | 0 | yes / yes |
  | 500 Hz AWGN 20 (`ULTRA_FORCE_WAVEFORM=OFDM_NARROW`, `--rx-filter 1250-1750`; the env is the operator's 500 Hz selection, the filter alone leaves both stations calling wideband and never connects) | 42 / 44 | PASS 840 / 830 bps | crc-ok / crc-ok | 2435/2435 | 0 | yes / yes |
  | MC-DPSK AWGN -3 (886 B) | 42 / 44 | PASS 80 / 80 bps | crc-ok / crc-ok | 487/487 | 0 | yes / yes |
  | wideband AWGN 20, 4 KB binary | 42 | PASS 1790 bps | crc-ok | 4096/4096 | 0 | yes |

  Every intercepted file was written mode 0644 with the quarantine xattr.
- GUI three-station smoke (ALPHA -> BRAVO, CHARLIE `--monitor` with auto-save): BRAVO's and CHARLIE's copies equal
  the sent file's sha256, both 0644 + quarantined; CHARLIE transmitted nothing. A second run sent a shell script
  named `notes<U+202E>txt.sh` with a zero-width space and an RLO inside: the Files table shows
  `notes‮txt.sh [executable]`, View shows `​` / `‮`, both stations saved it as `notes_txt.sh`
  (0644, quarantined), BRAVO's receive line says it is a script type.
- Not run: a libFuzzer target (the local toolchain ships no libFuzzer runtime to verify one with); the CI sanitizer
  job runs `OffAirFileFuzz` (not labelled slow).

## 2026-12-07: Monitor step 5 - joining a session mid-QSO, the rung ladder for lone frames, foreign burst groups dropped

**What was broken.** A monitor followed only sessions whose CONNECT (or CONNECT_ACK) it heard. Tuned in mid-QSO, or
with the CONNECT lost to its own fade, it showed nothing of the session: compact OFDM DATA frames carry no address
(their CRC-32C is XORed with the direction's seed, INV-OFDM-FRAME-001), and nothing created receivers for a pair it
heard only in control frames. Two open bugs of the mixed-audio gate: a direction receiver adopted the OTHER station's
burst group and then ate its own sender's next lone frame as an unarmed member (BUG-MONITOR-FOREIGN-DESCRIPTOR), and a
receiver that missed the connect pick decoded no lone frame (BUG-MONITOR-LONE-FRAME-NO-PICK: 500 Hz Good 10 dB two-way,
0 DATA frames): its frame-structure search tested only its own rung's pilot grid, so a frame on another grid was
never acquired, and one acquired was demodulated at the default rung. The monitor also printed `seq 0` on
TURNOVER / TURN_REQUEST, whose builders always write 0.

**What changed.**
- Seed solve (INV-MONITOR-SEED-001): `turbo::DecodeOptions` gained `extra_crc_seeds` (a codeword verifies against
  any listed seed; `matched_extra_seed` says which) and `solve_crc_seed` (a codeword the decoder CONVERGED on,
  `Stop::Stuck`, gives its seed: s = crc32c(info) XOR the sent CRC). `ofdm_frame::decodeSeedSearch` decodes a
  compact DATA frame against the seed book, else solves its seed: a CANDIDATE that must pass the compact header's
  CRC-16 (XOR s), a length that fits and the PRBS pad. Both empty / off by default: only a decoder with a
  `MonitorSeedBook` (`StreamingDecoder::setMonitorSeedBook`) uses them, and only `MonitorStation` sets one.
- `MonitorStation` (`Options::join_mid_qso`, on; `ultra prx --monitor --no-join` off): two scouts (wideband OFDM
  with its MC-DPSK beside it, and 500 Hz), connected with no session, no CFO certified across frames
  (`MonitorCfoPrior::Always`). A candidate is shown only once confirmed (`noteSeedCandidate`): a known direction's
  seed, a pair heard together (`notePairHeard`, <= 2 x 64), or a second held candidate of the seed with another
  seq (<= 32 seeds x 16 frames) - the last under placeholder addresses `?N` until a frame names the pair
  (`identifyPair` -> `MonitorEvent::Kind::Identified`). Any frame naming two stations not followed joins their
  session (`joinSession`, `SessionFollower::onJoin`, `SessionStart.joined`); a pair closed within the close
  timeout is not reopened by its repeated close. A receiver created without a session reference CFO uses the LTS
  pair's uniform prior over +-1/(2T) (`MonitorCfoPrior::WithoutReference`,
  `OFDMChirpWaveform::setCfoPriorUninformed`).
- BUG-MONITOR-LONE-FRAME-NO-PICK: the rung ladder (`setMonitorRungLadder`, monitor-only; on for a receiver until the
  follower's DataMode, always on the scouts). Acquisition: the frame-structure search also tests every pilot grid
  of the session ladder (`IWaveform::setStructureLadderPilotSpacings`, from `syncStructurePriorGridLocked`; built
  as a coherent constellation, each grid one more template in the detector's union bound - today sp5 and sp8, the
  500 Hz T 53.7 -> 54.8). Decode (`StreamingDecoder::recoverLoneFrameAtMonitorRungs`): a failed lone frame with
  LTS evidence is re-demodulated at the ladder's rungs, grouped by constellation / pilot grid / frame length, CRC
  decides; <= 7 demodulations (+1 restoring) and <= 7 decodes wideband, <= 10 at 500 Hz.
- BUG-MONITOR-FOREIGN-DESCRIPTOR: a frame decoded from station S makes every followed receiver that does not hear S
  drop a burst group it holds (`StreamingDecoder::abandonBurstGroupForMonitor`, the overflow path's reset).
- Front ends: the GUI window marks a joined session and an IDENTIFIED row and renames what it showed
  (`MonitorWindow::identifyAlias`); TNC `MONITOR START ... JOINED` and `MONITOR IDENT` lines; `MonitorTraffic` moves
  a placeholder direction's reassembly to the stations. `seq` is shown only where its builder sets it from ARQ
  state (`monitorFrameSeqMeaningful`: DATA, ACK / NACK but not the close's sentinel, MODE_CHANGE, BURST_HEADER -
  not TURNOVER / TURN_REQUEST and the other control frames, whose builders write 0) in the GUI window, the TNC FRAME
  line and the station's summary.
- Tools: `ultra prx --monitor --start SEC` (tune in late) and `--no-join`, `aid=` (address-free id) and `rekey`
  lines, join / candidate / ladder statistics; `tools/monitor_qso_gate.sh --start SEC --reference TAG` (placeholder
  frames scored by their re-keyed id or the reference's aid); `tools/tnc_scenario.py --scenario monitor_late`
  (CHARLIE turns MONITOR ON after the first message and follows the rest, transmitting nothing).


**Verification.**
- Build (Release); full CTest 149/149 (new: `MonitorJoin`; `MonitorStation` gained connect-with-scouts, seq, join,
  join off, noise and the ladder - wideband 16QAM R2/3 and 500 Hz QPSK R2/3; `MonitorTraffic` the identified
  placeholders, joined mid-QSO); replay corpus IDENTICAL vs the base fingerprints (`tools/replay_corpus.sh
  --compare`): the station path is unchanged.
- Full follow: corpus gate 264 -> 275 of 281 station DATA frames, 0 false; mixed-audio gate (36 runs) A>B 487 ->
  494 / 524, B>A 15 -> 18 / 18, 0 unexplained, 0 misattributed (`nb_good10_bidi_cfo7` seeds 42 / 44 0 -> 4+1 / 3+1,
  `wb_good10_bidi_cfo7` seed 48 BRAVO's reply 0 -> 1).
- Mid-QSO (`prx --monitor --start T`; T = just after the first DATA frame, 25 %, 50 %), coverage of the full-follow
  monitor's frames from T on: corpus 523 of 685 DATA frames (91.8 % without MC-DPSK), mixed audio 1053 of 1552
  frames (93.4 % without MC-DPSK); per class: wideband AWGN 107/114 and 120/128, Good 319/350 and 537/574,
  Moderate/Poor 35/36 and 159/171, 500 Hz 62/70 and 215/231, MC-DPSK 0/115 and 22/448 (corpus and mixed audio;
  table in `docs/MONITOR_MODE_DESIGN_2026_12_07.md` "Step 5"). False frames: 0 (the corpus score's one unmatched
  frame, in two cuts, is a DISCONNECT the sender's log shows it sent).
- False accept: all 68 candidates logged on the 25 % cuts (36 mixed-audio runs, 32 corpus recordings) carry the true
  seed; 10 minutes of noise: no decode attempt, no candidate; `MonitorJoin`: 600 noise blocks 0 converged, 960
  waterfall frames 536 true candidates / 0 false. Analytic: <= 2^-32 per wrong converged codeword to become a
  candidate, <= 2^-25 for its seed to be confirmed (about 2^-57 together).
- CPU (user / audio time, one `prx --monitor` run): step 4 0.159 / 0.131 / 0.133, join off 0.141 / 0.138 / 0.133,
  join on 0.241 / 0.230 / 0.256 (MC-DPSK Good -3 dB 258 s, wideband Good 5 dB 183 s, wideband Good 10 dB two-way
  56 s): the scouts cost about +0.1 of real time.
- GUI late-start smoke (two `ultra_gui -sim` stations over OTASim, AWGN 15 dB, CFO +-7.3 Hz; CHARLIE started
  with `--monitor` 35 s later, after the CONNECT and three messages): ALPHA's fourth message shown under `?1 -> ?2`
  (seed confirmed by its second frame), IDENTIFIED by BRAVO's TURN_REQUEST, the session joined mid-QSO, BRAVO's
  reply frame and the close shown, session ended on the DISCONNECT's ACK; CHARLIE never keyed (0 TX lines), all
  three exited 0. BRAVO's reply showed as its DATA frame, not as a message (the first message of a direction in a
  joined session is out of step, the rule kept). Window fix found there: a row renamed from a placeholder now
  shows the window's station name (`0x...`), as its From / To columns do.
- TNC: `tools/tnc_scenario.py --scenario monitor_late` PASS (AWGN 10 dB, seed 42): CHARLIE
  turned MONITOR ON after the first message, `MONITOR START ... JOINED` 4.5 s later, 11 frames, the session's last
  message shown (1 of the 3 sent after MONITOR ON: the first message heard in each direction is out of step, the
  rule kept from `MonitorTraffic`), `MONITOR END`, never keyed.
- Open: BUG-MONITOR-MCDPSK-NO-JOIN (new); BUG-STALE-GROUP-EATS-LONE-FRAME unchanged.

---

## 2026-12-07: Public files - competitor comparisons reworded, a neutral test callsign

Developer notes and archived campaign docs compared the modem against named commercial products (parity goals,
benchmark figures, "X-equivalent"); they now say "commercial modem". Mentions of the VARA HF host interface that
`ultra_tnc` emulates (ports 8300/8301, its command set, Pat's `varahf` transport) stay: they name the API, not a
competitor. `tests/test_auth_allowlist.cpp` used a real operator callsign and name as sample data: now `N0CALL` /
`Operator`. No code path changed (CTest `AuthAllowlist`).

## 2026-12-07: Monitor mode front ends - the GUI's Monitor mode and window, TNC `MONITOR ON|OFF`, passive reassembly

**What was missing.** The monitor station (`MonitorStation`, steps 1-2 below) ran only over a file
(`ultra prx --monitor`). The operator asked for "a monitor window showing on-air activity, decoded" (OFDM too), a
station that never transmits while it listens, and the same for TNC hosts. The GUI's developer flags
(`--monitor-ofdm`, `--monitor-ofdm-narrow`, `--monitor-mcdpsk`, `--monitor-mod`) joined one fixed mode without a
handshake and logged frames; they could not follow a session.

**What changed.**
- `src/gui/modem/monitor_runner.{hpp,cpp}` (new): `MonitorRunner` runs the `MonitorStation` on a thread of its own.
  Audio in through a lock-free single-producer ring of 20 s (`MAX_PENDING_SAMPLES`): the front end's loop never
  locks, allocates or waits (ultra_gui feeds RX from its render loop); overflow drops and counts. 20 ms blocks (the
  prx / replay block), the monitor's own `SpectralCarrierSense` (channel activity), events out through a bounded
  queue (4096, drops and counts). Never joined on the front end's thread: stopped, then released once finished.
- `src/gui/modem/monitor_traffic.{hpp,cpp}` (new): `MonitorTraffic`, passive reassembly per direction with the
  protocol's own rules - delivery by sequence number from the session's first frame or a window base
  (EPOCH_REBASE); a frame 16 (`selective_repeat_arq_policy::kMaxWindow`) past a missing one proves it retired, so
  its object is dropped, never shown with a hole; move epochs + OBJECT_RESUME as `Connection::handleDataPayload`;
  object-id dedupe of idempotent resends; text messages whole, binary blocks as their size, files by name and
  distinct bytes heard (offset-addressed, never written to disk); a mid-session join is out of step until an object
  boundary. `MonitorEvent` gains `Message`, `Binary`, `FileProgress` and the decoded frame's bytes (which never
  leave the monitor's thread); `MonitorStation` fills them (`ev.frame`, the PING's bandwidth, the end reason) -
  additions only.
- GUI: `ultra_gui --monitor` and an Operate-tab Monitor button (refused unless DISCONNECTED, with a log line). On:
  no probe or call answered (auto-accept / probes off, a parked call dropped), the receive audio goes to the
  monitor (`App::feedReceiver`; the waterfall as before), every TX chokepoint refuses and logs
  (`App::refuseTxWhileMonitoring`: `queueRealTxSamples`, `doQueueRealTxSamples`, `setPtt(true)`, `testPtt`); off
  restores call acceptance and probes, the station's receiver from an empty buffer. The Monitor window
  (`src/gui/widgets/monitor_window.{hpp,cpp}`, opaque): a scrolling log (UTC HH:MM:SSZ, from -> to, frame type /
  PING / session / message / data / file, waveform + modulation + rate, SNR, CFO, details; fixed columns sized to
  their widest value, Details stretches; a file is one row updated in place; a callsign learned from a later
  CONNECT_ACK replaces the hash in earlier rows and the session line; a DATA frame shows seq and size - its
  message has its own row, no raw preview; DISCONNECT and its ACK show no seq, their 0xFFFF is a sentinel), the
  sessions followed (stations, start UTC, length, the waveform/rate last heard, frames copied, frames missed, on
  the air / ended and why), the stations heard (last heard UTC, best SNR, frames, last waveform/rate; a station
  heard as a hash and named later is one entry), channel activity ("busy, not decoded yet": the monitor's carrier
  sense against its last decode), Clear, Follow tail, Show frames, Save log (the log as shown, UTC lines with the
  date, to a new `ultra_monitor_<YYYYMMDD_HHMMSS>Z.txt` in the receive directory; the text is built on the render
  thread, bounded by the 5000 rows kept, and written by `src/gui/widgets/monitor_log_file.hpp` on a thread of its
  own - the render loop never waits on the disk).
- UTC and copy quality (`src/gui/modem/monitor_utc.hpp`, `MonitorCopyTally` in `monitor_traffic.{hpp,cpp}`): every
  event carries the UTC its audio was heard (`MonitorEvent::utc_ms`), mapped by `MonitorRunner` each block - the
  block's last sample arrived the ring's backlog before the newest one pushed, which arrived about now - so a sound
  card's ppm offset never accumulates; one pure formatter (`utcClock`, no `gmtime`) for the GUI, the saved log,
  the TNC and the console. `MonitorCopyTally` stamps each frame of a followed session and its end with the
  session's copy: frames decoded (both directions), and DATA sequence numbers proven sent and not decoded (a
  sender numbers DATA frames consecutively within a move era, so a seq between two heard in one era was on the
  air; counted per direction and era, never before the first or after the last frame heard - the move epoch is
  not reset with the seqs, so not even "a session starts at 0" is assumed; a resend that fills a gap removes it;
  a gap 16 behind the newest seq, or below an EPOCH_REBASE frame, is final). Not counted: missed control frames
  and burst members a descriptor announced but the monitor did not decode (MonitorStation reports decoded members
  only). The station reports a session's end before the frame that ended it (the DISCONNECT's ACK), so the end is
  stamped after the block's events and counts that frame.
- TNC: `MONITOR ON|OFF` (docs/TNC_INTERFACE.md, "Monitoring the frequency"). `WRONG` while connected, calling or
  disconnecting; while on `CONNECT` and `LISTEN ON|ASK|CQ` are `WRONG`, probes are not answered, `TNCBridge::tick`
  drops any queued TX audio before PTT could follow and `queueTx` refuses; events as `MONITOR PING / START / END /
  FRAME / MSG / DATA / FILE / LOST` command-port lines (`src/tnc/tnc_monitor.{hpp,cpp}`; each with the UTC its
  audio was heard, HH:MM:SSZ; END with `copied= missed= dur=`; FRAME `seq=-` for DISCONNECT), never another station's
  bytes on the data port; a new host connection turns it off (hosts that never send it see no change); the console's
  `/monitor on|off`, restored when the console takes over again.
- Removed: the GUI developer flags `--monitor-ofdm`, `--monitor-ofdm-narrow`, `--monitor-mcdpsk`, `--monitor-mod`
  (no KEEP list, tool or test used them; REMOVAL_BACKLOG "GUI developer monitor flags"). Kept: `--monitor-audio` /
  `--monitor-device`, prx's chirp acquisition.
- `tools/tnc_scenario.py --scenario monitor`: a third TNC, CHARLIE, `MONITOR ON` on the same lobby while ALPHA
  and BRAVO connect, exchange a SENDMSG each way and disconnect; pass = CHARLIE reports START, both messages' text,
  END, refuses LISTEN ON / CONNECT, keys nothing and puts nothing on its data port. CHARLIE hears both peers at
  +cfo/2 (OTASim's CFO is per receiving station; the design doc's step 3 gap). CTest `TncScenarioMonitor`.

**Test verification.**
- Build (Release, macOS): clean - the same 29 linker + 1 vendored-header warnings as the base build, none in a
  touched file.
- CTest: 147 of 147 passed (565 s). New / extended: `MonitorTraffic` (a message from out-of-order + duplicated
  fragments shown once and whole; an object id resent not shown again; a fragment missed for good, proven 16
  sequence numbers on, never shown, the messages around it are; a mid-session join; OBJECT_RESUME across a move
  epoch; file progress with a resend counted once; a binary block as its size; `MonitorRunner`: 30 s pushed onto
  the 20 s ring drops exactly 10 s and returns, the thread decodes, a stop is asked and the thread ends without a
  join), `TNCSession` (MONITOR ON/OFF and its refusals, LISTEN / CONNECT refused while on, OFF restores LISTEN
  ON / ASK / none, an offered call voided, MONITOR lines only while on; every line format incl. `seq=-` for
  DISCONNECT), `TNCBridge` (a monitor answers nothing, places no call, does not listen, and queued TX audio never
  keys PTT; MONITOR ON ends a re-ACK grace), `TNCConsole` (`/monitor on|off`, MONITOR lines for a person),
  `TncScenarioMonitor`.
- Replay corpus: `tools/replay_corpus.sh --compare fp_c1_a fp_ui` IDENTICAL (the station's receive path is
  unchanged when Monitor mode is off).
- `tools/tnc_scenario.py --scenario monitor`: AWGN 10 dB seed 42 PASS (START at 7.8 s, both MSG lines verbatim at
  15.2 / 23.8 s, END "DISCONNECT acknowledged" at 28.5 s, 8 frames, 0 transmissions); ITU Good 10 dB seed 44 PASS
  (the monitor missed ALPHA's CONNECT in a fade: the session started on the CONNECT_ACK and ALPHA stayed its hash
  `0x536C71`; both messages verbatim, END, 0 transmissions). `--scenario short,listen_ask` AWGN 10 dB seed 42: both
  PASS.
- GUI, three stations over one OTASim lobby (AWGN 15 dB; ALPHA calls BRAVO, a message each way, BRAVO hangs up;
  CHARLIE `ultra_gui -sim --monitor --exit-after`): CHARLIE logged the session, both messages verbatim and the end
  ("DISCONNECT acknowledged"), 0 TX refusals (nothing tried to transmit), 0 samples / 0 events dropped, and all
  three exited 0. The window was checked on its screenshots (frame log, messages, stations table).
- After the window polish, UTC, copy quality and Save log (re-run where they touch): build clean (0 errors, no new
  warning). CTest `MonitorTraffic`, `MonitorStation`, `TNCSession`, `TNCBridge`, `TNCConsole`, `TNCServer`,
  `TncScenarioMonitor`, `TncScenarioConsole`: 8 of 8 passed. `MonitorTraffic` adds UTC (HH:MM:SSZ; 23:59:59.999
  stays 23:59:59; a leap day; the audio-to-UTC mapping), the copy tally (a gap; its resend fills it; a gap final a
  window behind; a retired seq heard again; a move era's own numbering; the 16-bit wrap; the other direction; the
  end carrying the frame that ended the session; another pair's frames not counted) and Save log (a 1 MB save's
  `start()` returned in 27 us, the file read back equal, one save at a time, the result taken once); `TNCSession`
  pins every line in UTC, END with and without the copy, `seq=-` for DISCONNECT; `TNCConsole` the person's
  `[monitor HH:MM:SSZ]` lines and END's "(n frames copied, m missed, s s)". `tools/tnc_scenario.py --scenario
  monitor` (now also checks END's copy fields): AWGN 10 dB seed 42 PASS, `END 23:50:42Z ALPHA BRAVO copied=8
  missed=0 dur=21`; ITU Good 10 dB seed 44 PASS, `copied=8 missed=0 dur=28` (ALPHA stayed `0x536C71`: the monitor
  started on the CONNECT_ACK). GUI three-station smoke: all exit 0, CHARLIE 0 TX refusals, 0 samples / 0 events
  dropped; its screenshot shows the UTC column, names in place of hashes, DATA rows without a preview, DISCONNECT
  without a seq, and the Sessions row "ALPHA -> BRAVO, 0:22, OFDM QPSK R1/2, 8 copied, 0 missed, ended:
  DISCONNECT acknowledged". Each smoke station now runs in a directory of its own: the first screenshots read an
  `imgui.ini` an earlier build had saved in the worktree (columns auto-fitted to an empty table, 14-28 px), which
  overrides a table's initial widths. Not re-run (untouched): the replay corpus and the full CTest (147 of 147
  before this polish).
- The smoke's OTASim server: `ota_simulator serve --shutdown-deadline-sec` is the gRPC drain deadline after
  SIGINT/SIGTERM (`tools/ota_simulator.cpp:438-452`), not a lifetime: the server runs until signalled, as
  `gui_qso_scenario.sh` (`kill "$SERVER_PID"`) and `tnc_scenario.py` (SIGTERM) do. Not a simulator bug: the smoke
  script waited on a server it never signalled; it now stops it like `tnc_scenario.py`.

## 2026-12-07: Monitor mode step 3 - per-path OTASim channel, a listen-only station, the mixed-audio gate, per-direction CFO

**What was missing.** A monitor hears both ends of a QSO, each through its own path, at its own dial offset. OTASim
modelled CFO, clock and fading per RECEIVING station (`--lobby-rx-cfo-hz BRAVO:+D,ALPHA:-D`): a third station would
have heard both ends at one offset through one fade. There was no listen-only station and no gate that scored the
monitor against what the two stations decoded.

**What changed.**
- Simulator (INV-SIM-PATH-001): every sender->receiver pair is its own path (`SessionConfig::pathConfig`, its own
  Watterson stream `channel:path:<i>><j>` without noise, offset dial(i) - dial(j), clock(i) - clock(j), the sender's
  PA and SNR profile); the receiver sums its paths, adds its noise once (on the path whose offsets match the
  configured peer's, stream `channel:rx:<j>` as before), then its IF filter and level (`createReceiverChannelModel`).
  Per-station `--lobby-dial-hz`, `--lobby-dial-profile-scale`, `--lobby-clock-ppm`; the per-receiver maps stay as
  an offset on every path into that receiver. `gui_qso_scenario.sh --cfo-hz D` -> ALPHA +D/2, BRAVO -D/2 (they still
  hear -D / +D); `--clock-ppm P` -> -P/2, +P/2; `--cfo-profile` -> dial-profile scales +-0.5. Listener:
  `--lobby-listener ID=FILE` (`SessionContext::registerListener`: hears like a station, cannot transmit, raw float32
  written each tick, skipped by the sample-clock readiness check); `gui_qso_scenario.sh --monitor-listener[=DIAL_HZ]`
  (MONITOR at 4.1 Hz by default -> OUT/monitor_rx.f32).
- Gate: `tools/monitor_qso_gate.sh` (the QSO with `--record --monitor-listener`, each station's recording replayed by
  `ultra_replay`, `ultra prx --monitor` over the listener's audio, scored per direction: DATA / control frames by
  FNV-1a 64 as multisets, monitor-only frames classed resend twin / sent / UNEXPLAINED, misattributed frames;
  `--score-only DIR --tag T` re-decodes the same audio with another binary).
- Monitor: per-direction session CFO (`MonitorStation::isolateSessionCfo`, INV-MONITOR-CFO-001; snapshot/restore
  through `ModemEngine::SessionCfoState` / `StreamingDecoder::cfoTrackerState` / `CFOTracker::State`, used by the
  monitor only); the follower connects the initiator's receiver on the first frame past the handshake when the
  CONNECT_ACK was missed (BUG-MONITOR-CONNECT-ACK-MISSED-NO-RECEIVER); TRACE lines name the receiver whose log
  lines follow (`[monitor] rxN <label> block`), DEBUG lines each checkpoint / restore.

**Verification.**
- Two-station equivalence: old per-receiver chain vs per-path `SessionContext`, AWGN+PA+level+clock / Good+dial /
  Moderate+dial profile / Poor+IF+VOX+SNR profile: 24 of 24 receive streams bit-identical; CTest `SessionPaths`
  (that, a listener changes nothing and cannot transmit, per-sender offsets 1010/990/985/975 Hz, independent fades
  rho 0.17 vs 1.00, one noise floor).
- Mixed-audio gate, seeds 42 and 44 (wideband AWGN 20 8 KB, Good 10 / Good 5 / Moderate 15 / Good 10 at 7.3 Hz 4 KB;
  500 Hz AWGN 20 / Good 10 / AWGN 20 at 7.3 Hz; MC-DPSK AWGN -3; two-way messages at 7.3 Hz on all four classes, plus
  seeds 45-48 Good 10 and 45-46 Moderate 15), every QSO PASS: one-way DATA 395 of 419 (AWGN and MC-DPSK all; misses
  are the monitor's own fades, Good 5 dB and 500 Hz Good 10 dB), two-way A>B 92 of 105, B>A 15 of 18, control 35/36
  and 37/40; 0 unexplained and 0 misattributed frames in 36 runs. Tables: docs/MONITOR_MODE_DESIGN_2026_12_07.md
  "Step 3 as built and measured".
- CFO isolation, same audio before/after: frames more than 1 Hz from their sender's offset 17 of 136 -> 7 (mean error
  0.55 -> 0.32 Hz); frames +1 / -1 (the -1: BUG-MONITOR-FOREIGN-DESCRIPTOR, open); one-way runs identical.
- Corpus gate (`ultra prx --monitor` over the replay corpus recordings): 264 DATA frames matched, 0 monitor-only
  (unchanged). Replay corpus vs fp_c1_a: IDENTICAL. CTest: all pass.

Open (KNOWN_BUGS): BUG-MONITOR-FOREIGN-DESCRIPTOR, BUG-MONITOR-LONE-FRAME-NO-PICK, BUG-STALE-GROUP-EATS-LONE-FRAME.

## 2026-12-07: Monitor mode steps 1-2 - shared station actions, the session follower, `ultra prx --monitor`

**What was missing.** A monitor (a listen-only station that decodes other stations' sessions,
`docs/MONITOR_MODE_DESIGN_2026_12_07.md`) needs the station's receiver driven the way the station's protocol drives
it. That code lived in two copies: the replay's private `applyAction` (`src/replay/replay_runner.cpp`) and
`StationCore::onConnectionChanged`. And `ultra prx`'s brute-force receivers decoded 7 of 46 session OFDM DATA
frames (BUG-PRX-NO-SESSION-OFDM-DATA, the entry below).

**What changed.**
- Step 1 (no behaviour change): `src/gui/modem/station_action.{hpp,cpp}` - `StationAction` (moved from
  `src/replay/event_timeline.hpp`, which keeps the name as an alias), `StationAddresses` / `stationAddressesFor`,
  `applyStationAction(ModemEngine&, action, addresses)` (the replay's `applyAction`) and
  `applyConnectionStateToModem` (the modem side of a connection-state change). `StationCore::onConnectionChanged`
  calls it: the same modem calls in the same order (the idle waveforms and `endCall()` at DISCONNECTED moved from the
  diagnostics switch into it, ahead of a text-only journal line). The replay gains `endCall()` at DISCONNECTED, as
  the live station had.
- Step 2: `src/gui/modem/monitor_station.{hpp,cpp}` - `MonitorStation` (an idle receiver - disconnected, no
  callsign - plus two direction receivers per followed session, every one a synchronous `ModemEngine` fed the same
  blocks on the monitor's thread; no transmitter), `SessionFollower` (heard frames -> station actions: CONNECT ->
  the responder's receiver connected with its addresses, the CONNECT's waveform (forced, else 500 Hz from the call's
  chirp, else OFDM), its PHY mask and the handshake confirmed, the idle receiver that decoded the CONNECT adopted so
  the CONNECT's chirp CFO seeds the session; CONNECT_ACK -> the pick on both; DISCONNECT -> both to the close; the end
  on the close ACK, the close timeout, CONNECT_NAK, a new CONNECT, or the protocol's own peer-silent link-loss bound
  mirrored from `Connection::peerSilentLinkLostMs` / `configureArqForCurrentDataMode`), `MonitorEventQueue` (a
  bounded single-producer ring: never blocks the receive path, drops and counts when full). Identical frame bytes from
  two receivers are one frame unless one receiver reports them again (a retransmission). Burst pad members are not
  reported.
- `src/main.cpp`: `ultra prx --monitor FILE` runs the monitor over a recording (prx's line style, a frame id = FNV-1a
  64 of the frame bytes, the replay fingerprints' hash). prx's default receiver set is unchanged. `ultra ptx`
  interleaves its OFDM DATA frames (carrier-LDPC, as a session does) - the same hunk as b8b3a3a7, carried here
  because CTest `CliLoopback`'s OFDM QPSK case fails without it on this branch's base.
- Measured, not guessed: what the follower derives. Bravo's journal (its recording is ALPHA's air only) cut to that
  one direction: 177 of 281 DATA frames with connected/disconnected, 238 with the handshake confirmed at connect,
  266 with the waveform too (MC-DPSK as the wideband guess 265). A first version that also followed the receiver's
  waveform crossings lost the OFDM half of the wideband AWGN 3 dB session (9 of 33): removed - dual-listen carries
  crossings.

**Test verification.**
- Replay corpus: `tools/replay_corpus.sh --compare <fp_c1_a> <fp_mon2>` IDENTICAL (16 sessions, both stations).
- Corpus gate, `ultra prx --monitor` over each case's two recordings vs the station's replay decodes (FNV multisets,
  pad members excluded): 264 of 279 DATA frames, exactly the frames of the one-direction replay bound, 0 frames the
  station did not decode. Per case in the design doc. The 15 missing: 11 descriptor-lost groups that decode at the RX
  rung prior (the station's own tone ACK), 4 first-group frames that need the connect pick (in the CONNECT_ACK, the
  other direction: the mixed-audio gate, step 3).
- CTest `MonitorStation` (new): the follower's actions for CONNECT / CONNECT_ACK (either first) / DISCONNECT and its
  ACK / CONNECT_NAK / silence past the link-loss bound; a compact DATA frame (OFDM and MC-DPSK) decodes in its own
  direction's receiver and not in the other's; the queue keeps 8 of 100 pushes with no consumer, counts 92 drops,
  stays FIFO, and 200 k pushes against a slow consumer return in ~1 ms; one heard CONNECT opens one follow with three
  receivers, the end of audio frees them. Full CTest: see the commit.
- Found, not changed: a data mode applied to a connected OFDM receiver after `setConnected` is overtaken by the idle
  modulation `setConnected` queued on the decoder's descriptor channel (`streaming_decoder.cpp:565-567`): QPSK R1/4
  until the first descriptor (BUG-CONNECTED-DATAMODE-OVERTAKEN). BUG-PRX-NO-SESSION-OFDM-DATA: `prx --monitor` is
  the follower its fix named; prx's default stays until the GUI/TNC monitor lands.

## 2026-12-07: Manual call accept answers through the auto-accept path; "Ask before accepting calls" (GUI) and LISTEN ASK (TNC)

**What was wrong (BUG-MANUAL-ACCEPT-DIVERGED).** `Connection::acceptCall` (an operator accepting a parked
CONNECT) was a drifted copy of the auto-accept answer: its own rung pick (no adaptive ladder, no PAPR
correction, MC-DPSK always DQPSK R1/4); a CONNECT_ACK that never carried PHY_MASK_V1 while the responder had
already set it when parking (the ends then disagree on the interleaver: no OFDM DATA decodes); a hash-only
CONNECT answered or NAKed to the callsign "REMOTE". No front end could reach it: the GUI never turned
auto-accept off and the TNC never accepted a parked call. The operator kept manual accept as a feature.

**What changed.**
- One answer path: `handleConnect`'s post-admit statements are `Connection::answerInboundConnect`
  (`connection_handlers.cpp`), run unchanged by auto-accept and by the operator's accept; PHY_MASK_V1 is set
  only when answering. The old `acceptCall` body, its `ManualAcceptPick` helpers and the `pending_forced_*`
  fields are deleted (`connection_session.cpp`, `connection.hpp`).
- `Connection::ParkedCall` (the caller's latest CONNECT, its callsign or none, time since heard, the
  operator's decision): one call at a time (a second caller is logged, not answered); the caller's retries
  refresh it without a new notice. Accept / Reject answer at once while the caller still listens for its
  last CONNECT, `since_heard <= parkedCallAnswerWindowMs() = interval - 3A` (interval =
  `connectRetryIntervalMs()` = 4A + 30 ms, A = `connectControlFrameAirtimeMs()`: the CONNECT heard, the
  answer, and one frame of latency budget; 5078 ms wideband); later, the decision is answered on the
  reception of the caller's next CONNECT, as auto-accept answers. Reject is a CONNECT_NAK by the caller's
  hash. The parked call is withdrawn - an EMPTY incoming-call notice - when its caller is silent past
  `parkedCallSilenceLimitMs()` = 1.5 x interval + (interval + 30 ms) + A (55.6 s wideband: the longest retry
  gap with jitter, one listen-before-talk hold and a longer retry frame), on `connect()`, on a session reset,
  when the TNC turns LISTEN OFF (`dropParkedCall`), and after it is answered.
- `ProtocolEngine::acceptCall` / `rejectCall` queue the answer and key it on the next `tick()`, as an
  automatic answer is. Keyed from inside the call (the first gate run), the CONNECT_ACK reached the GUI while
  the station was still DISCONNECTED: the pre-connection carrier sense held it (the caller's CONNECT had just
  ended) and discarded it as a stale probe once the session was CONNECTED; the caller connected only on its
  retry (61 s for the run, 37 s auto).
- GUI: Settings > Station "Ask before accepting calls" (`ask_before_accepting_calls`, off, saved),
  `App::applyCallAcceptance` -> `ProtocolEngine::setAutoAccept`; the prompt clears on the withdrawal; the
  Accept / Reject buttons log the result. `ultra_gui --ask-before-accept` (this run only, never saved) and
  `--accept-delay-ms N` (the scripted `--auto-accept` clicks Accept N ms after the prompt).
- TNC: `LISTEN ASK` (auto-accept off, probes answered), `INCOMING <call>` (callsign, or `0x` + the 24-bit
  hash), `ACCEPT` / `REJECT` (`WRONG` with nothing offered), `CANCELINCOMING <call>` when the offer is gone,
  `CANCELPENDING` when an accepted caller gives up; a standing LISTEN ASK resumes after a session. Console:
  `/listen ask`, `/accept`, `/reject`. LISTEN ON / OFF / CQ unchanged. `docs/TNC_INTERFACE.md`.
- `tools/gui_qso_scenario.sh --manual-accept[=DELAY_MS]`: BRAVO runs `--ask-before-accept --accept-delay-ms
  DELAY_MS` (default 0); every other default unchanged.

**Test verification.** `test_protocol`: a full manual handshake lands both ends on PHY_MASK_V1; a CONNECT
answered manually and automatically gives the same CONNECT_ACK (waveform, modulation, rate, cw, rung id,
PHY_MASK_V1, addressee) and both key it only after CONNECTED; a hash-only CONNECT is ACKed and NAKed by hash;
inside the window the answer goes at once, past it nothing is keyed until the retry; expiry, a second caller,
`connect()` and auto-accept turned back on withdraw it. `TNCSession` (15 LISTEN ASK cases), `TNCBridge`,
`TNCConsole`. ctest 143/144 (CliLoopback `ofdm_qpsk` fails identically on the clean base 253c6a80). Replay
corpus vs `fp_c1_a`: IDENTICAL. GUI gate, AWGN 20 dB, 7.3 Hz, seed 42, 4 KB: `--manual-accept` PASS 38 s
1790 bps (BRAVO parked the CONNECT at 12.86 s, answered 17 ms later, ALPHA connected at 16.37 s);
`--manual-accept=9000` PASS 63 s 1790 bps (accepted at 21.87 s, past the 5078 ms window; answered ALPHA's
M-FSK retry on reception at 34.78 s); default (auto-accept) PASS 37 s 1790 bps. Every run: both ends
PHY_MASK_V1, OFDM data to 16QAM R2/3, file CRC OK.

## 2026-12-07: Seven more long functions split into named stages (no behaviour change); replay fingerprints tone ACKs; `ultra ptx` OFDM frames interleaved

**What was wrong.** After the first round of splits (below) the next-longest functions on the core path were
still 200-275 lines of interleaved stages: `ModemEngine::transmit` 250, `StreamingDecoder::decodeCurrentFrame`
213, the tone-ACK monitor's `runDetectionPass` 233, `SelectiveRepeatARQ::handleDataFrame` 275,
`Connection::acceptCall` 223, `OFDMDemodulator::processPresynced` 229, MC-DPSK `demodulateMfskSoft` 207.
And the replay corpus could not prove a tone-ACK detector change neutral: its fingerprint held each detection
only as an opaque hash among the frame lines.

**What changed (extract-method only; every body moved verbatim, same order, same floating-point operations).**
- TX (`modem_engine.cpp`): `transmit` 250 -> 52 lines over one `TxFramePlan` (`selectTxWaveform`,
  `selectTxModulationAndRate`, `classifyTxFrame`, `chooseTxPreamble`, `armHandshakeFrameEncoding`,
  `encodeTxFrame`, `recordTxFrame`, `shapeTxFrameAudio`).
- RX frame loop (`streaming_ofdm_decode.cpp`): `decodeCurrentFrame` 213 -> 101 (`resumeSearchWithoutWaveform`,
  `sliceFrameFromRing`, `rejectUnusableSoftBits`, `armMarkedGroupHead`, `settleMcDpskChirpCfoStep`,
  `advancePastDecodedFrame`); the pilot-CFO feedback call and the RAII scopes stay where they were.
- Tone ACK (`tone_burst_ack_monitor.cpp`): `runDetectionPass` 233 -> 50, per rung over a `RungScan` (scan
  window, detect, semantic rejections, trace, decode gates, pre-arm drop, repeat suppression, record, report,
  consume).
- ARQ / protocol: `handleDataFrame` 275 -> 28 (`handleInWindowDataFrame`: store, trace, batch threshold,
  tail-gap NACK, ACK plan, SACK; `handleOutOfWindowDataFrame`: below-window file salvage, report, SACK);
  `acceptCall` 223 -> 40 over a `ManualAcceptPick` (to be replaced: manual accept is being rebuilt on the
  auto-accept answer path, BUG-MANUAL-ACCEPT-DIVERGED).
- OFDM / 16-FSK demodulators: `processPresynced` 229 -> 50 (`resetFrameState`, `selectCoarseCfo`,
  `estimateChannelFromTraining`, `publishPresyncedPassContext`, `demodulateDataSymbols`,
  `logFirstCodewordLlrStats`); `demodulateMfskSoft` 207 -> 22 over an `MfskFrame` context
  (`correlateMfskTones`, `estimateMfskNoiseAndSignal`, `publishMfskObservation`, `estimateMfskToneAmplitudes`,
  `computeMfskSoftBits`, `updateMfskFadingIndices`, `updateMfskDataAidedSNR`).
- Replay (`replay_runner.cpp`, `divergence_report.*`, `tools/replay_corpus.sh`, `docs/REPLAY_CORPUS.md`): the
  JSON report lists every tone-ACK detection (stream offset, ACK/NACK, group seq, frame mask, rate hint, rung
  command, drive advisory, move epoch, symbol length, Hamming-corrected blocks - the integer fields), and each
  fingerprint carries them as `tone_ack` lines after the frame lines; `--compare` names the part that moved.
- `ultra ptx` (`src/main.cpp`): its OFDM DATA frames are carrier-LDPC interleaved, as a session's are. The
  morning's `prx` change (its OFDM receivers interleaved, entry above) broke the CliLoopback OFDM QPSK case
  (a multi-codeword frame ptx sent un-interleaved); the proof below caught it.
- Docs: map / KNOWN_BUGS / REMOVAL_BACKLOG / CLAUDE.md file:line references remapped to the moved code
  (`ULTRA_TONE_ACK_TRACE` is now read in `traceDetectorResult`, `tone_burst_ack_monitor.cpp:318`).

**Test verification.** Each split alone, on its own base: build clean, CTest 144/144, replay corpus IDENTICAL
(32 bundles). TX: audio byte-identical on 167 `transmit()` / `transmitBurst()` cases and 16 `ultra ptx`
outputs. Tone ACK: frames and all 66 tone-ACK detections identical. Demodulators: every replay frame's JSON
including the float fields (`snr_db`, `sync_corr`, `cfo_hz`) identical, all 32 080 replay log lines identical
once two wall-clock fields are masked; the instrumented corpus ran `processPresynced` 450 times and every line
of `demodulateMfskSoft` and its helpers. The five together: build clean, replay IDENTICAL
(frames and tone ACKs), CTest 143/144 - CliLoopback's OFDM QPSK case, the ptx/prx mismatch above - and CliLoopback
passes after the ptx fix; TNC sweep 18 (real time, the same 90 runs as sweep 17): 90/90 PASS, total 12 689 ->
12 610 s against round one (-0.6 %) and 12 758 -> 12 610 s against the code before both rounds (-1.2 %), every
channel within +-4.7 %, the largest single gap +80 s (simultaneous, Good 10 dB seed 44), inside the single-run
fade-alignment spread (round one's largest was +98 s).

## 2026-12-07: Monitor mode designed; `ultra prx` OFDM receivers get the session's addresses and PHY mask

**What was wrong (BUG-PRX-NO-SESSION-OFDM-DATA).** An operator asked for a monitor window (on-air activity,
decoded, OFDM included; listen-only). Its starting point, `ultra prx` ("decode every frame" of a recording),
decoded 7 of 46 session OFDM DATA frames on four corpus recordings (1 / 6 / 0 / 0 of the stations' 12 / 20 / 8 /
6), all through the OFDM decoder its MC-DPSK session receivers run beside theirs. Its OFDM receivers lacked the
session's callsign hashes (compact OFDM frames seed their CRC from them since 2026-11-12) and PHY_MASK_V1 (every
current session interleaves its OFDM frames), and each receiver is joined to a connected session from the first
sample, so it locks on the handshake chirps and never follows the session.

**What changed.** `src/main.cpp`: with `-s/-d`, prx's OFDM receivers get the session addresses
(`setMcDpskSessionAddresses`) and the carrier-LDPC interleaver, as its MC-DPSK session receivers had the
addresses; the help text says session DATA (MC-DPSK and OFDM) decodes only with `-s/-d`. No measurable gain on
its own (still 7 of 46; a burst descriptor sets the interleaver per group anyway): the state-timeline cause
stays open. `docs/MONITOR_MODE_DESIGN_2026_12_07.md`: the monitor
as a session follower - the station's own receiver driven by the events a listener derives from the air
(CONNECT, CONNECT_ACK, descriptors, DISCONNECT), shared by the GUI, the TNC (`MONITOR ON|OFF`) and prx; the
two-station mix (per-direction CFO) and the simulator's per-station dial offsets it needs.

**Test verification.** Replay with each station's journal cut to the events a listener can know (the connect
pick, the PHY mask, connected / disconnected; no GUI log, no mid-session rate changes, no crossings): 159 of
160 DATA frames over 12 corpus sessions (wideband, 500 Hz, MC-DPSK) - the design's premise. prx after the
change: 7 of 46, as before.

## 2026-12-07: The seven longest core functions split into named stages (no behaviour change)

**What was wrong.** After the dead-code and switch removals the code had one path per feature, but the core
path still ran through a handful of very long functions where a change meant reading hundreds of lines of
interleaved stages: `estimateChannelFromLTS` ~760 lines, `Connection::tick` ~520, MC-DPSK `demodulateSoft`
~490, `Connection::handleConnect` ~470, `updateChannelEstimate` ~390, `equalize` ~345,
`SelectiveRepeatARQ::handleAckFrame` ~310 (the turn-token work of 2026-12-06/07 spent much of its time
following `tick` and the handlers).

**What changed (extract-method only; every body moved verbatim, same order, same floating-point operations).**
- OFDM equalizer (`channel_equalizer_lts.cpp`, `channel_equalizer_pilot.cpp`, `channel_equalizer_equalize.cpp`,
  declarations in `demodulator_impl.hpp`): `estimateChannelFromLTS` 760 -> 102 lines over an `LtsTraining`
  context (`accumulateLtsSymbols`, `estimateLtsResidualCfo`, `estimateLtsSignalAndNoise`,
  `measureLtsFrequencySelectivity` / `FadingIndex` / `DelaySpread`, ...; the training loop that ran twice -
  first pass and the re-process after a CFO correction - is one helper, the first pass alone logging and
  counting symbols, as before); `updateChannelEstimate` 393 -> 97 (`applyPilotCommonPhaseCorrection`,
  `smoothPilotsAndMeasureTemporalNoise`, `interpolateDataCarrierChannel`, `updatePilotSnrEstimate`, ...);
  `equalize` 345 -> 14 (`mmseEqualizeDataCarriers`, `accumulateDecisionDirectedEvm`, `applyMeasuredLlrNoise`,
  the genie diagnostics in their own helpers).
- MC-DPSK (`multi_carrier_dpsk.cpp`): `demodulateSoft` 492 -> 39 over a `DpskFrame` context
  (`demodulateDifferentialPhases`, `fitClockOffsetRotation`, `trackCommonPhaseJitter`,
  `remeasureCorrectedPhaseNoise`, `computeSoftBits`, `excludeTrailingSilence`, `updateFadingIndices`).
- Protocol: `Connection::tick` 517 -> 33, one step per state (`tickProbing`, `tickConnecting`, `tickConnected`
  -> hold timers, peer silence, yielded-turn wait, first-turn yield, file-cancel confirm, turn request,
  responder handshake timers, MODE_CHANGE retry, ARQ round; `tickDisconnecting`); the early exits (peer lost,
  half-open release, close grace) return a bool the caller honours at the same point. `handleConnect` 467 -> 48
  (`admitInboundConnect`, then `answerConnect`: inputs, waveform, entry rung, commit, CONNECT_ACK, over a
  `ConnectEntryPick` struct in place of ~17 locals). `handleAckFrame` 311 -> 96 (`ackAdmissible`,
  `retireCumulativelyAckedFrames`, `markSackedFrames`, `maybeFastRetransmitBaseHole`).
- One reader per operator switch: `ULTRA_LOCK_RATE` was read with its own getenv in 3 places, now
  `operatorLocksRate()`; `ULTRA_MAX_OFDM_RATE` was parsed in 3 places (initiator, responder, the latent
  controller's rung ceiling), now `operatorMaxOfdmRate()` (both `waveform_selection.hpp`, read live as before).
- Follow-up (the dead code and stale comments the splits made visible; same proof): MC-DPSK's
  `carrier_mag_sq_sum` (summed, never read) removed, and `excludeTrailingSilence` reads the symbol magnitudes
  `demodulateDifferentialPhases` cached instead of demodulating every symbol a second time; the pilot CPE
  correction rotates only the pilot carriers (the data carriers' H is re-interpolated from them before anything
  reads it); an always-true `!pilot_carrier_indices.empty()` test, a redundant `valid_symbols > 0` wrapper, a
  dead `snr_db = 15.0f` initialiser and an unused `<cstring>` include dropped; four comments corrected (the
  MC-DPSK constellations are DBPSK and DQPSK alike, the jitter tracker is a decision-free M-th-power estimate
  with a centred moving average, the data constellations are at unit AVERAGE power, a truncated LTS comment).
- Docs: 30+ file:line references in the map and KNOWN_BUGS remapped to the moved code (several were already
  stale and now point at the code they name, e.g. the duplicate-object drops `connection_handlers.cpp:1351/1384/1398`).

**Test verification.** Each of the three changes alone: build clean, CTest 144/144, replay corpus IDENTICAL
(32 bundles) against the base fingerprints; protocol diff reviewed with `--color-moved` (every non-moved line a
signature, call, `break` -> `return`, or the context struct). The three together: build clean, CTest 144/144,
replay IDENTICAL; TNC sweep 17 (real time, 90 runs: seeds 44/45 over AWGN 3, ITU Good 5/10, Moderate 15 and
Poor 15, nine scenarios) against sweep 15 on the base code: 90/90 PASS, total 12 758 -> 12 689 s (-0.5 %),
every channel within +-2.3 %, the largest single gap +98 s (bulk_then_short, Good 5 dB seed 44: inside the
+-100 s fade-alignment spread of single runs). The follow-up on top: CTest 144/144, replay IDENTICAL.

## 2026-12-07: Evidence-priced TURNOVER preamble tried and reverted - a turn token is lost to the fade, not its preamble

**What was tried (b2bb8120, reverted the same night, never on main).** TNC sweeps 13/14 had a light-preamble
TURNOVER (one LTS pair, 0.21 s) unheard 44 % of the time at ITU Good 5 dB, and "every full-preamble
TURNOVER heard (145 of 145)". On that reading the TURNOVER's preamble was decided on a per-session record
(heard = the peer's DATA followed, lost = the peer asked again; light while the expected loss cost stayed
under the anchor's 1.2 s; a reassert always full).

**Why it was reverted.** Sweep 16 (the change against the commit before it, seeds 44/45 matrix + seeds 46-49
turn scenarios at Good 5 / AWGN 3, every run PASS) took the full branch only 11 times in 138 runs (a lost
light TURNOVER is mostly retried by the requester on MC-DPSK and answered there), and 2 of those 11 were lost
too; time over the 114 pairs moved -0.6 %, inside the fade-alignment noise (single runs +-100 s). The
premise was wrong: the "145 full TURNOVERs" were almost all MC-DPSK replies. On OFDM a turn token is lost when
its one R1/4 codeword lands in a fade - a full anchor finds it and the decode fails (Good 5 dB seed 44: anchor
found, LTS in-band 0.0 dB, EVM effective QPSK -2.4 dB, 0 of 1 codeword). First-try TURN_REQUESTs show it: the
light ones lost at Good 5 dB 32 of 93, the ones the engine forced to the full anchor 41 of 80; not collisions
(1 of 118 lost requests overlapped the peer's transmission; lost and heard ones alike arrived ~4 s after the
peer's last). The light turn tokens of 2026-11-30 stand: the preamble does not decide the loss. Filed with
the corrected cause as BUG-TURN-TOKEN-LOST-IN-FADES.

## 2026-12-06: A re-acquisition inside a turn whose end a member stated keeps that end

**What broke (BUG-REACQUIRE-REARMS-AIR-CEILING).** A session's compact OFDM DATA frame says which of its
turn's frames it is (INV-OFDM-FRAME-001), and a decoded member sets the receiver's air gate - the instant
before which no ACK keys - to the turn's real end. When a later member of the turn faded, the warm cadence
gave up, the group-start search re-found the burst on a member and read it as a group start, and
`armProvisionalBurstAirGate` re-armed the descriptorless ceiling (~11 s) from there: the known end was
lost. TNC sweep 13, Good 5 dB seed 44 `short` (900 B): the turn's ACK was held 11.4 s, then dropped as it
could no longer end before the sender's resend; the sender resent all 8 frames at its timeout (transfer
69 s; 19 s on main, whose sixth frame decoded in that run). Seen once in ~100 TNC runs, never in the GUI race.

**What changed.** `StreamingDecoder::position_turn_end_abs_`: the end a member's position states, recorded
at every classic-path member that carries one (`streaming_ofdm_decode.cpp`, beside the gate's own
refinement), rewound wherever the gate is (reset - the ring's sample count restarts -, `setMode`, the
false-connect reset). `armProvisionalBurstAirGate` stops the ceiling at it for an anchor before it - a
half-duplex peer starts no group before its own turn ends, so that anchor is a member of the known turn -
and forgets it at an anchor at or after it (a new turn). INV-ACK-TURN-001 extended.

**Tests.** `BurstStructureMemberAnchor` gains `runReacquiredMemberKeepsKnownEndTrial`: six compact members
behind a descriptor, the descriptor and member 0 lost, member 3 faded out, a noise floor 30 dB under: the
latest gate end after the fade ran +10.9 s past the turn's end before the fix (the trial FAILED on
a61a7f6a), +0.0 ms after; every other trial of `test_burst_stale_geometry` passes.

**Proof.** Build clean; ctest 144/144; the replay corpus (32 bundles) decodes to the IDENTICAL frame sequence.
TNC sweep 15 (9 scenarios x 5 channels, seeds 44/45, paired with main and with the carrier-sense commit's
sweep 14): **90/90**, 12 758 s - main 12 571 (+1.5 %), sweep 14 12 659 (+0.8 %, per channel -0.8..+0.5 %
except AWGN 3 +4.7 %, three seed-45 runs). The known end held the gate twice, both the case fixed: Good 5 dB
`short`, seed 44 (frame 3 of 8 placed the end; the burst re-acquired at a later member 1.4 s before it; the
ACK left 0.9 s later; the run 156 -> 124 s against sweep 14, 168 s in sweep 13 where the bug fired) and
seed 45 (frame 2 of 6, 2.1 s before the end; ACK 1.6 s later; that run's 900 B turn was slower, 13.8 ->
31.7 s, from a frame its first group lost to a fade before the cap fired).

## 2026-12-06: One carrier sense - the energy CCA merged into the spectral sensor, which gains a whole-band test; the tone ACK's VOX fill

**What was there.** Two carrier senses. `ModemEngine::channelIdleForTx` was the AND of the energy CCA
(`ChannelBusyDetector`: in-band RMS over twice its median floor, busy from ~+5 dB, consulted only in OFDM
sessions) and `SpectralCarrierSense` (every mode, hears down to -10 dB). Behind an AND the more sensitive
test decides, so the energy CCA added nothing there; it kept two jobs of its own: (1) a tone ACK for a group
this station has just decoded read the energy CCA alone (the spectral block test still reads that
transmission's tail for ~0.36 s) - so in MC-DPSK such an ACK had no carrier sense at all; (2) the peer's VOX
release (INV-TX-RELEASE-001) ran from the energy CCA's last busy instant in OFDM, a reading that is stale
under +5 dB (OFDM sessions run from ~3 dB), and from the last decode in MC-DPSK, which is early when a burst's
last frames fail.

**What the first merge got wrong (found by its own proof, never committed).** The spectral sensor was
per-bin only. Every narrowband signal of the modem stands ~19 dB above its in-band SNR in a 2048-point bin,
but OFDM is flat over its band: no bin stands above the rest, and a bin finds wideband OFDM only from ~+9 dB
in-band - the energy CCA's job, deleted with it. GUI race, AWGN 10 dB with a 50/500 ms VOX on both
stations: at a group boundary BRAVO's single-frame test could not see ALPHA's burst tail, its VOX-release
estimate ran early, and ALPHA, still keyed, never heard the ACK. The same race showed the tone ACK's own
VOX bug (BUG-TONE-ACK-NO-VOX-FILL, below; on main as well) and the gate's one-hour cap
(BUG-SIM-DEADLINE-CAP).

**What changed.**
1. `SpectralCarrierSense` gains a single-frame test on the same periodograms and floors (`active()`,
   `lastActiveAt()`): the newest periodogram alone, held two hops (43 ms) - a signal on the air now, let go
   within ~0.1 s of the audio's end.
2. Beside the per-bin test, a band test (both in the block and in the single frame): each passband bin's
   power over its own floor (the energy test done per bin, so a filter's slope is no signal), summed, over
   its mean. Its law on noise is Gamma by two moments: the variance from the exact power correlation of
   Hann periodograms of white noise across bins and overlapping frames (|sum w[n] w[n+d hop]
   e^-i2pi j n/N|^2 / (sum w^2)^2: 4/9 between neighbours; shape 59.4 one periodogram, 223.3 the block for
   115 bins - the eigenvalues of the exact covariance give the same), plus the floors' estimation spread,
   plus the excess the band's own noise blocks show (a wandering level is measured, not assumed away).
   The 6 per hour budget is split half per bin (block x7.02 / frame x17.6 at 48 blocks) and half over the
   band (x1.31 / x1.63 on white noise). The Gamma fit's tail is light at that level by 1.1x (block) and 1.4x
   (frame) against the exact law (saddlepoint on the covariance's eigenvalues): thresholds 0.15 % / 0.9 % low,
   left as is. Bins held at the stopband floor are out of the sum.
3. The band holds the floors: a band hit starts a signal episode that lasts until the band reads under its
   noise law's median, and no bin learns in it (censoring with hysteresis: without it a -3 dB OFDM
   transmission, under every bin's threshold and now and then under the band's, became the floor within
   seconds - the missed blocks were learned and also widened the band's measured spread). An episode
   longer than 40 s (any key-down) is the band's new level, learned in every bin. Cost: a noise rise of
   ~1 dB or more holds busy up to 40 s (each caller's hold is bounded); to watch on hardware.
4. `ModemEngine`: `channelIdleForTx` is the block test alone; `channelActiveForTx` (the single-frame test)
   replaces `channelBusyByEnergyForTx` for the group-boundary ACK in `StationCore` (first check and deferred
   loop), now in every mode; `peerTxReleaseRemainingMs` runs from the latest of the last decode and both
   tests' last hits (an early end keys into the release, a late one only waits). The CCA log line prints
   `band= thr=` beside the per-bin peak.
5. The tone ACK's VOX trigger fill (BUG-TONE-ACK-NO-VOX-FILL): on a VOX-keyed station
   `StreamingEncoder::encodeToneBurstAckWithLeadFill` runs the first symbol's tones back into the lead-in
   (after the 30 ms relay floor, phase-continuous, 5 ms ramp), as OFDM frames and the connect already did.
6. OTASim's `--shutdown-deadline-sec` cap 3600 -> 86400 (BUG-SIM-DEADLINE-CAP).
7. A local close no longer throws away a held group-boundary ACK (BUG-LOCAL-CLOSE-DROPS-HELD-ACK, found by
   this change's TNC sweep: the single-frame test holds such an ACK ~0.1 s for the peer's burst tail, and a
   host that closes in that window lost it - the peer resent its delivered data into the close and never
   heard the session end). `Connection::LocalCloseCallback` fires before the teardown edge and the
   DISCONNECT; `StationCore::onLocalClose` sends the held ACK first, as main's undeferred ACK went.
8. Deleted: `ChannelBusyDetector` (class, config, test, `ULTRA_CARRIER_SENSE_DEBUG`),
   `carrierSenseActiveForTx`, `channelRms` / `channelQuietThreshold`; comments that still described the
   energy CCA.

**Tests.** `SpectralCarrierSense`: band shapes 1.3846 for two bins (= 4 / (2 + 8/9)), 59.41 / 223.32 for
115; band thresholds on white noise x1.312 / x1.635 (an independent derivation: 1.309 / 1.633); noise alone
3 false busies in 2400 s (4 expected), the single-frame test 0 in 600 s; OFDM-like bursts (wideband 59
carriers, 500 Hz 21 carriers) and broadband noise read within 80 ms at -2 dB, found to -4 dB (4/4 seeds;
before: per bin from ~+9); the single-frame test reads OFDM through at +2 dB (wideband) / +5 dB (500 Hz),
lets go 0.084 s after its end, last hit +0.024 s; a 20 s OFDM transmission at -3 dB is read to its end; a
carrier that stays and a 10 dB noise rise are the floor after the 40 s horizon; tone ACKs to -10..-12 dB,
16-FSK-like to -8, chirps to -6, as before. `StreamingDecoderToneBurstMonitor`: the VOX fill case above.
`ConnectionAdaptive`: a local close fires its callback once, before the teardown edge and the DISCONNECT;
the peer's close never fires it. `UltraGuiOtaClient`: only StationCore registers it.

**Proof.** Build clean (macOS clang, every target); `SpectralCarrierSense` and the VOX-fill test pass (12 ms
rung through a 50 ms VOX attack: 1 detection with the fill, 0 without); ctest 144/144; the replay corpus
(32 bundles) decodes to the IDENTICAL frame sequence. GUI race against main 71473709 (both arms at once, 7.3 Hz
CFO; an earlier race of this change compared against 7ced08ba by mistake and is not counted):

| case | main bps / s | this change bps / s |
|---|---|---|
| MC-DPSK AWGN -5, 1 KB | 40 / 242 | 40 / 243 |
| MC-DPSK Good -3, 1 KB | 40 / 261 | 40 / 261 |
| AWGN 3 s44, 2 KB | 280 / 82 | 280 / 82 |
| Good 5 s44, 4 KB | 240 / 160 | 240 / 160 |
| Good 5 s45, 4 KB | 520 / 88 | 460 / 97 (one more round, fade alignment) |
| Good 10, 8 KB | 1090 / 83 | 1080 / 83 |
| Moderate 15, 4 KB | 1130 / 48 | 1090 / 51 |
| Good 20, 21 KB | 2380 / 93 | 2370 / 93 |
| 500 Hz AWGN 10, 4 KB | 450 / 99 | 450 / 101 |
| AWGN 15, RX gain -40 dB | 2130 / 51 | 2120 / 51 |
| AWGN 15, RX gain +10 dB | 2120 / 51 | 2120 / 51 |
| VOX 50/500, AWGN 10, 8 KB | **FAIL** 0 / 523 (6 of 24 ACKs heard) | 1560 / 66 |
| VOX 50/500, Good 20, 8 KB | **FAIL** 0 / 523 | 1560 / 63 |

TNC sweep (9 scenarios x 5 channels, seeds 44 and 45, paired with main; the change's binaries copied, both
arms at once): sweep 13, before item 7: main 90/90 in 12 571 s, this change 89/90 in 12 827 s (+2.0 %) - the
one FAIL, Good 5 dB seed 44 `both`, was the held ACK a local close threw away (item 7). Sweep 14, with item
7: **90/90 in 12 659 s (+0.7 %)**; the local close flushed a held ACK 10 times. Per channel AWGN 3 -1.7 %,
Good 10 -0.1 %, Good 5 +2.2 %, Moderate 15 +0.5 %, Poor 15 +2.9 %. One run carries the total: `pingpong` at
Good 5 dB seed 44, 178 -> 397 s in both sweeps - its first light TURNOVER was lost (24.7 s; reasserted on
MC-DPSK at 36 s), which moved the session's data ~12 s onto a fade: two silent rounds crossed it to MC-DPSK
at 57 s, and it flapped between waveforms for the rest of the run (main, ~12 s earlier, never crossed).
Without that run: 12 393 -> 12 262 s (-1.1 %). The lost TURNOVER is BUG-TURN-TOKEN-LOST-IN-FADES (pre-existing,
open).

## 2026-12-06: Two diagnostic probes deleted; the open bug list and the change log split from their history

**What was there.** (1) `ULTRA_TNC_ACCUM_PROBE`: an environment switch that ended a production TNC process
(`std::_Exit(0)`) at its first burst flush - a probe from a finished accumulation investigation. (2) The sync
ring's audio noise-floor EMA (`SyncRingBuffer::noise_floor_`), updated on every search hop with absolute
clamps (0.0005 / 0.001) and a 0.025 split (`CORR_NOISE_THRESHOLD`), read only by the `ULTRA_BURST_RMS_DIAG`
log line and passed to `chirpSyncQualityDb`, which ignored it. (3) `docs/KNOWN_BUGS.md` was 7 872 lines, 6 600
of them fixed bugs; `docs/CHANGELOG.md` 28 791 lines back to January - both are read first by every session.

**What changed.** (1) The probe is gone; `ULTRA_TNC_FLUSH_LOG` keeps the flush log. (2) The EMA, its member,
reset, threshold constant and parameter, the `ULTRA_BURST_RMS_DIAG` block and the unused argument are gone;
the relative erasure gate's inputs stay logged (an erased frame's `energy lost` warning, a kept frame's RMS
in the physical diagnostics). No decision read any of it. (3) Fixed bugs moved to `docs/KNOWN_BUGS_FIXED.md`
(289 entries, unchanged, newest at the top); CHANGELOG entries before 2026-11 to
`docs/archive/CHANGELOG_2026_01_TO_08.md` (unchanged). CLAUDE.md and docs/README.md point at both;
the release-blocker line no longer names a 0.2.1 version.

**Proof.** Build clean; `SyncControllerPhase` 39/39; ctest 145/145; the replay corpus (32 bundles, 573
decoded frames) decodes the same frame sequence as c0676cfb's build in every bundle. The moved doc text
is byte-identical to the original sections.

## 2026-12-06: CLAUDE.md's summary tables gave stale floors and rates

**What was there.** The floors table listed OFDM_NARROW at ~17.6 dB ("pre-audit"); the specification and
waveform tables gave the 500 Hz mode ~450 bps and ~17 dB, and MC-DPSK -6 dB and 938 bps (no measurement
behind it). **What changed.** The measured values: 500 Hz AWGN -3 dB PASS (60 bps, 0 dB 150-160 bps; GUI
2026-12-04 entry), ~950 bps on a 24 KB AWGN 20 transfer at 32QAM R2/3 (~1090 steady state, 2026-12-03 entry);
MC-DPSK -12 dB on 16-FSK R1/4 (the floors table) and ~90 bps at DQPSK (GUI 2026-11-13). Docs only.

## 2026-12-06: The spectral carrier sense learns its floor per bin from noise only, decides every block, and every hold it can cause is bounded

**What broke (review before merge, nothing on main).** The first floor rule skipped decisions and learning
on a block whose median bin sat 13 dB under the floors (meant for a rig muted while it transmits). (1) A
strong signal that ducks a rig's AGC drops every noise bin that far: the sensor read busy only at the
signal's onset block and idle through the rest of a strong tone ACK - the collision this sensor was built
to stop. (2) Every bin's floor became the level of any transmission lasting 2.9 s (70 % of the 4.1 s
history): after a strong OFDM turn (per-bin SNR >= ~11 dB) the next quiet blocks read as muted, were never
learned, and each new burst reset the 15 s relearn timer - the receiver was blind to the end of the session,
and DBPSK/DQPSK MC-DPSK carriers stopped reading busy 2.9 s into a burst. (3) In MC-DPSK and 500 Hz sessions
the sensor reaches two holds that had no bound: a MODE_CHANGE retry polls without spending budget (the old
geometry's ARQ retries wait behind it), and the GUI's deferred in-QSO DATA waited for 2 s of quiet with no
deadline - a CW or RTTY station on frequency would stall them. (4) A tone ACK for a group just decoded was
deferred by the sensor's own tail (up to ~0.36 s; measured 70-310 ms, 0-8 a run). (5) Test messages
claimed budgets the checks did not assert.

**What changed.** `SpectralCarrierSense`: every block is decided once the sensor is ready. Each bin keeps its
own history and learns a block only while it reads as noise there - under the threshold, and over the noise
law's 1 % lower quantile (7.1 dB under the floor: muted, ducked by an AGC, or only a strong signal's
leakage; a first cut at 13 dB under let a ducked tone's 31 dB sidelobe leakage, 0.075 of the floor, into
the history and the floors fell, the new test's first run); a bin outside that range for 40 s (longer than any key-down
of either station: 3-frame MC-DPSK bursts measured to 32.5 s) is learned again, so a carrier that stays or a
noisier band becomes the floor. `ModemEngine::channelBusyByEnergyForTx` (the energy sensor alone) for a tone
ACK of a group this station has just decoded, in `StationCore`'s first check and its deferred loop: that
transmission has ended (the same reason decoder evidence is ignored there). `Connection`: a MODE_CHANGE retry
is held for a busy channel at most one retry interval and then keyed (INV-PING-LBT-001's rule for the
handshake). `App`: in-QSO DATA waits for a clear channel at most 40 s (`kInQsoDataMaxDeferMs`).

**Tests.** `SpectralCarrierSense`: noise budgets asserted as stated (<= 4 per 600 s at 1 expected, <= 10 in
the 2400 s at 4 expected); a +20 dB tone ducking the AGC by 20 dB reads busy through it and idle after; a
12 s +20 dB broadband burst reads busy to its end and a -5 dB tone ACK 2 s after it is read; 8 fixed carriers
at 0 dB read busy for 30 s; a carrier that stays and a 10 dB noise rise are the floor after the 40 s horizon;
a 20 dB drop for 20 s and a 3 s blank read nothing, during or after; thresholds finite and falling at every
depth 16-48. `ConnectionAdaptive` (`test_mode_change_retry_waits_for_clear_channel_without_spending_budget`):
a retry held a whole retry interval keys and spends its budget.

**Proof.** `SpectralCarrierSense` passes (noise from x0.197; the ducked tone busy 1 1 1, after 0 0; every
case); ctest 130/130; the replay corpus decodes the same frame sequence in every bundle. GUI race against
the base without the sensor (7ced08ba, 11 cases, 7.3 Hz CFO): all PASS, 10 equal or faster (Moderate 15 dB
51 -> 48 s, rx gain +10 dB 57 -> 54 s); Good 5 dB seed 44 95 -> 118 s - that case ran 95-177 s on the base
over four races, and its one carrier-sense event was a PONG held ~0.2 s (a PONG waits the sensor's hang
after the PING: connect +0.2 s in 3 of 11 cases). No tone ACK was deferred in the MC-DPSK cases (the first
cut: 8 and 7 a run). TNC sweep 9 (the first cut) 90/90; TNC sweep 10 (this change, 5 channels x 2 seeds x 9 scenarios)
90/90, 11 178 s in all against 11 105 s for sweep 8 without the sensor (3d2c94ed). CI 47666788006 green on
every OS; main fbc3885d.

## 2026-12-06: The spectral carrier sense holds at most one frame of input

**What was there.** `SpectralCarrierSense::observe` appended each call's whole input to its buffer before
slicing frames: a tool handing ModemEngine a whole recording at once (10 min = 115 MB) had it copied.

**What changed.** The buffer holds at most one 2048-sample frame; the frames, and so every decision, are
the same. `SpectralCarrierSense` case 6: one call and 20 ms chunks reach the same peak ratio.

**Proof.** 302fe3f2 plus this change: `SpectralCarrierSense` passes (23.530 both ways); ctest 130/130; the
replay corpus decodes the same frame sequence as before in every bundle.

## 2026-12-06: cleanup: what clang's unused-code warnings find

**What was there.** A build with `-Wunused-private-field -Wunused-but-set-variable -Wunused-function
-Wunused-const-variable -Wunused-variable` flagged 18 sites outside thirdparty. Dead: `session_summary.cpp`
`saw_fault` (the fault reasons are what the summary reports), `BLOCK_LENGTH` in the LDPC encoder and decoder,
`App::renderOperateTab`'s `total_height`, `app.cpp`'s `isInQsoDataFrame` / `isDisconnectTeardownControlFrame`
(StationCore has the live copies), `App::file_browser_open_`, `SettingsWindow::current_tab_`, the
StreamingEncoder's last preamble branch (it parsed the frame header into an unused `is_data_frame` and did
what the branch above it does: the two are one branch now), `neg_limit` in the LTS phase-slope estimate,
`delay_spread_ms` / `doppler_spread_hz` in `handleConnect`, `test_papr_reduction`'s `maxAbs`, the
`total` of the new SpectralCarrierSense test, and in `tools/papr_tx_measure` `ctrl_block` and the anchor
in-band pair (with the empty `if` it left). Kept: `socket_compat.cpp`'s `closeIfValid`, used only on Windows. GCC's `-Wunused-result`
(Linux CI): `App::enqueueOperatorEvent` now tests `try_lock()`'s result directly (it tested `owns_lock()`
next).

**What changed.** Deleted. CLAUDE.md's two `presets::balanced()` construction sites pointed at the wrong
lines (now `modem_engine.cpp:26`, `app.cpp:435`).

**Proof.** 2227e6b6 plus this change: ctest 130/130; the replay corpus decodes the same frame sequence as
before in every bundle.

## 2026-12-06: cleanup: fields written but never read

**What was there.** `Connection::data_ladder_rung_id_` (set on every data-mode change and reset, read by
nothing; the `rung_id` it was set from still picks the ladder rung), `ConnectionStats::connects_initiated` /
`connects_received` (incremented, never read), OTASim's `cfo_phase_inc_` (computed per channel, the CFO is
applied by `analyticFrequencyShift` from `actual_cfo_hz_`), and the OTASim audio client's
`OtaAudioStatus::reconnect_attempt` with the `attempt` argument of `setStatus` that only fed it (the
attempt number is in the status text).

**What changed.** Deleted.

**Proof.** cbfbb7d2 plus this change: ctest 130/130; the replay corpus decodes the same frame sequence as
before in every bundle.

## 2026-12-06: CI: the sanitizer job's limit is 120 minutes

**What broke.** Two Build Matrix runs on unchanged code (47633961577 on e07994f1, 47639804104 on e5b44378)
ended "cancelled": the Sanitizer job hit its 60-minute `timeout-minutes` in the CTest step, every other job
green. The same code passed in 47630671136 with ~29 minutes of ASan tests; in 47639804104 every test took
1.8-2.0x as long (StreamingMCDPSK 1218 -> 2417 s, CallBandwidth 384 -> 695 s, EngineConcurrency 107 -> 188 s):
a slower runner, not the code.

**What changed.** `.github/workflows/build-matrix.yml`: the sanitizer job's `timeout-minutes` 60 -> 120, with
the measurement in a comment. The gate that pushes `main` still requires every job green.
**Proof.** The next Build Matrix run.

## 2026-12-06: Carrier sense hears what the energy test cannot - a per-bin spectral sensor in every mode (BUG-CLOSE-RETRY-BLIND-TO-TONE-ACK)

**What broke.** TNC sweep 6, Good 5 dB seed 45 `bulk_then_short`: ALPHA's last DISCONNECT copy keyed 0.4 s
into BRAVO's backstop tone ACK; BRAVO, keyed, never heard the copy's chirp, and the close failed. The
listen-before-talk was the energy CCA alone: in-band RMS over twice its floor, busy from ~+5 dB in-band,
and consulted only in OFDM sessions (`carrierSenseActiveForTx`). A 5 dB tone ACK sits at that threshold
and under it in a fade; in MC-DPSK sessions nothing sensed the channel at all (DISCONNECT and MODE_CHANGE
retries, the listen-before-ACK, the GUI's deferred TX).

**What changed.** `audio::SpectralCarrierSense` (INV-CS-SPECTRAL-001), fed every RX chunk beside the energy
CCA, required idle by `ModemEngine::channelIdleForTx` in every mode. Every signal of the modem is
narrowband over tens of milliseconds (tone ACK tones, 16-FSK, the MC-DPSK carriers, the chirps' sweep): in a
2048-point Hann bin (35 Hz of noise bandwidth against the 2900 Hz in-band reference) a tone stands ~19 dB
above its in-band SNR. The sensor averages four periodograms (50 % overlap) and tests each bin of 200-2900
Hz against its own floor - the 30th percentile of its last 4.1 s of block powers - at a threshold from the
noise law alone: Gamma with Welch's shape for the window (3.84), the floor estimate's spread folded in,
for 6 false busies per hour over all 115 bins. Busy holds 250 ms after the last hit. Exact zeros (a keyed
simulated station) are neither decided nor learned. No absolute level is read. (Its first floor rule - a
block 13 dB under the floors read as a muted input, neither decided nor learned - was replaced before
merge: see "The spectral carrier sense learns its floor per bin".) The CCA log line now carries
`spectral=idle|busy|learning peak= thr=`.

**Tests.** `SpectralCarrierSense`: the Welch shape and thresholds; noise alone - white at sigma 1e-3, 1 and
30, an SSB skirt (4th-order 300-2700 Hz), a 500 Hz IF filter - 0 false busies in 2400 s; busy within 300 ms
(measured 40-80 ms) of a tone ACK (the real encoder) at 0 dB with 50 ms symbols and -5 dB with 200 ms,
16-FSK-like tones at 0 dB, a chirp pair at +6 dB, a broadband burst at +6 dB; a carrier that stays is the
floor after 3.1 s; a 3 s blank and a 20 dB drop read nothing. Measured reach (4 seeds): tone ACK -10..-12 dB
in-band, 16-FSK-like -8, chirp pair -6, broadband -2.
**Proof.** 7ced08ba plus this change: `SpectralCarrierSense` passes; ctest 130/130; the replay corpus decodes the
same frame sequence as before in every bundle (the receive path is unchanged). GUI race against 7ced08ba
(same seed both arms, 7.3 Hz dial offset), elapsed s off -> on: MC-DPSK AWGN -5 dB 242 -> 245, Good -3 dB
339 -> 286; OFDM AWGN 3 dB 82 -> 82, Good 5 dB seed 44 125 -> 118, seed 45 73 -> 66, Good 10 dB 61 -> 61,
Moderate 15 dB 55 -> 51, Good 20 dB 55 -> 56 (1920 -> 1880 bps); 500 Hz AWGN 10 dB 99 -> 99; receive gain -40
dB 76 -> 76, +10 dB 57 -> 55 (INV-RX-LEVEL-001); every run PASS. The sensor read busy in 25-39 % of the
once-a-second CCA lines - about the share of time each station hears its peer - and a tone ACK waits for it
only at the peer's tail (0-8 deferrals a run, 70-310 ms each). TNC sweep 9 on this build was still running at
commit time.

## 2026-12-06: cleanup: struct fields nothing reads

**What was there.** `ModemConfig`'s "ARQ settings" (`frame_size`, `max_retries`, `arq_timeout_ms`: the ARQ
reads its own `ARQConfig`), `speed_profile` with its `SpeedProfile` enum (written by the two presets, read by
nothing), `symbol_guard` (0 everywhere; the modulator's guard loops never ran), `ModemStats::bytes_sent` /
`bytes_received` / `frames_retransmitted`, `ARQConfig::turnaround_ms` / `rx_buffer_size`,
`SyncResult::snr_estimate`, `CodeParams::num_check_rows` (always `parity_bits`), and the unused
`diagnostics::BundleFile`. Each name appeared only at its declaration (or its writes) in src, include,
tools and tests.

**What changed.** Deleted; `getSymbolDuration()` is `fft_size + CP`. Two comments that named
`symbol_guard` updated (`symbol_timing_contract.hpp`, `ofdm_link_adaptation.hpp`).

**Proof.** 3d2c94ed plus this change: ctest 129/129; the replay corpus decodes the same frame sequence as
before in every bundle.

## 2026-12-06: Every chirp search runs the FFT correlation - the down-chirp search near a window's end no longer misses weak or offset chirps (BUG-CHIRP-TD-COARSE-GRID)

**What broke.** `ChirpSync::detectChirpTemplate` sent buffers under two templates (48000 samples wideband)
to a time-domain correlation. The up-chirp search never has one (the dual chirp needs 52800), but the
down-chirp search does whenever the up chirp sits late in the window (up at 60000-67200 of 120000: the
search span after it is 40800-48000). That path differed from the FFT one twice. It searched a 1 ms grid
(48 samples) and refined only around the grid's best point, but the wideband chirp's correlation peak is
1 / 2400 Hz = 20 samples to its first null: a down peak between grid points (a dial offset moves it 2 x 10
samples per Hz against the up chirp) read as low as 0.16 of its height. And it accepted at the fixed 0.15,
the threshold the 2026-11-22 fix took off the FFT path because it refused the weaker half of a -10 dB
PONG's dual chirp (noise floor ~0.04 in white noise, ~0.11 behind an SSB filter). The sliding window
usually caught the pair one or two 100 ms steps later on the FFT path; a search with no later window (a
deferred exact window, a hint search) lost it. The 48-sample grid suits only the 500 Hz chirp (half its
peak width): a constant for one chirp.

**What changed.** `detectDualChirp` calls `detectChirpTemplateFFT` for both halves; `detectChirpTemplate`
(the dispatcher and the time-domain path) and `computeComplexTemplateCorrelation` are deleted. The FFT
path searched lags 0 .. N - 1 - M; it now includes the last, N - M.

**Tests.** `ChirpCfar` case 6: a wideband dual chirp whose up chirp is at 62000 of 120000 (down search 46000
samples) is found with both halves at -10 dB in white noise (6 seeds; the down halves read under 0.15) and
at -4 dB with a dial offset of 0.6-5.4 Hz (the down peak 12-36 samples off the old grid).
`test_ping_gap_spectral`: a printf with one argument more than its conversions.
**Proof.** 91f453d1 plus this change: `ChirpCfar` case 6 finds 6/6 at -10 dB (all six down halves read under
0.15) and 6/6 at -4 dB with the offsets; ctest 129/129; the replay corpus decodes the same frame sequence as
before in every bundle. TNC sweep 8 on this build (90 runs): 90 PASS.

## 2026-12-06: cleanup: the chirp is always the up/down pair - the `use_dual_chirp` switch and two log-only computations deleted

**What was there.** `ChirpConfig::use_dual_chirp` and `MultiCarrierDPSKConfig::use_dual_chirp`, true by default
and set true again by `ModemEngine` and `OFDMChirpWaveform::getChirpConfig`; nothing set them false. Their
single-chirp branches never ran: `ChirpSync::generate`/`getTotalSamples` (an up-chirp alone),
`detectDualChirp` (an up-chirp match with no CFO), `detectDualChirpWithEarlierRecovery`,
`MCDPSKWaveform::detectSync` (training start from the up-chirp) and `getPreambleSamples`, the PING
gap-noise spans in `streaming_ofdm_decode.cpp`, and the config-change checks of the StreamingEncoder and
StreamingDecoder. And two computations whose only output was a DEBUG log line: every 10th
`detectDualChirp` recomputed the template energy and a 24000-sample correlation at the fixed buffer
position 20000 (a chirp's position in a streaming window is anywhere), and `initFFT` summed both template
spectra (2 x 131072 bins).

**What changed.** The switch and the single-chirp branches are deleted; the two computations with them.
The comment on `generate` keeps why it is a pair (an up-chirp alone couples CFO and timing).
Docs: file:line refreshed in MODEM_INFRASTRUCTURE_MAP (§1-§7), INVARIANTS (chirp CFO and correlation
locations; `computeComplexTemplateCorrelation` had pointed at log lines) and CLAUDE.md (`tx_filter_`).

**Proof.** e5b44378 plus this change: ctest 129/129; the replay corpus decodes the same frame sequence as
before in every bundle.

## 2026-12-06: The sync search no longer skips audio when its cursor wraps; a control step-down changes the control frame and re-derives the window (BUG-SYNC-CURSOR-ORIGIN-JUMP, BUG-MCDPSK-CONTROL-STEP-SAME-PHY, BUG-MCDPSK-STEPDOWN-KEEPS-WINDOW)

**What broke.** TNC sweep 5 (e07994f1, 90 runs): 89 PASS. AWGN 3 dB seed 44 `pingpong`: the 180 B reply never
arrived. Two older bugs in a row. (1) BRAVO answered ALPHA's TURN_REQUEST with a TURNOVER at once; ALPHA's
search cursor, walking ALPHA's own blanked transmission in 100 ms steps, wrapped onto position 0 of its full
50 s ring. `SyncController::acquireSearchWindow` took cursor 0 with a wrapped ring for "never searched" and
moved it to the write head, 1.2 s past the TURNOVER's chirp. In the code since the first StreamingDecoder:
`reset()` rewinds the cursor and the fed count together, so the branch only ever fired on a real wrap, where a
cursor that has only stepped since its reset lands once per 50 s - an idle station dropped ~2.5 s of
unsearched audio there each lap. (2) ALPHA re-sent the request 24 s later, and the retry stepped the MC-DPSK
rung from 16-FSK-F to 16-FSK (R8). 16-FSK-F is 16-FSK with half-length compact DATA frames: its control
frames are 16-FSK's, so the step made the request no more robust (the same 232704 samples went out) and only
moved the data that followed to frames twice the length BRAVO expected. And the step set the rung alone: the
ARQ window stayed 16-FSK-F's 3. After the TURNOVER ALPHA sent 3-frame 16-FSK bursts (32.5 s); the receiver
derives the window from the rung it decodes (16-FSK: 1), so BRAVO ACKed while ALPHA was keyed. Every ACK was
lost and ALPHA dropped the link at 296 s.

**What changed.** (1) The cursor-initialisation block in `acquireSearchWindow` is deleted: cursor 0 is a ring
position like any other, and only the load-shed skips audio. (2) A control frame's step down (R5 close
retry, R8 TURN_REQUEST retry, R9 first request) goes to the next rung whose control frame is another PHY
(`connection_policy::mcDpskControlRungBelow`): DQPSK -> 16-FSK-F as before, none from 16-FSK-F. (3) The R8
step goes through `Connection::applyMcDpskTxModulation`, like the receiver's command and the RTO step-down:
the window and timeouts follow the rung, and a rung that cannot carry the session block is refused (the
request then goes at the current rung). R5's step sends no data and still sets the rung alone.

**Tests.** `SyncControllerPhase` (`test_cursor_at_the_ring_origin_searches_its_backlog`): a cursor at the origin
of a full ring with 2.6 s unsearched gets a window that starts there (before: the search skipped to live).
`WaveformFollow` (`test_mcdpsk_turn_request_step_down_rederives_the_window`): a DQPSK TURN_REQUEST retry into
silence at 4 codewords steps to 16-FSK-F with 16-FSK-F's window (2, DQPSK's is 3) and a new ACK timeout; a
16-FSK-F retry keeps its rung and window (before: 16-FSK at window 3); `test_mcdpsk_close_retries_step_down`:
the third DISCONNECT copy stays at 16-FSK-F. `LinkControlPlan`: R5, R8 and R9 from 16-FSK-F plan no step.
**Proof.** 8cb07420 plus this change: the three tests pass (39/39, 241/241, 48/48), ctest 129/129, and the
replay corpus decodes the same frame sequence as before in every bundle. TNC sweep 6 (8cb07420, before this
change) lost a close to (1): Good 5 dB seed 45 `bulk_then_short`, the listener of BRAVO's OFDM session shed to
2.6 s behind live, took two 100 ms steps onto ring position 0 and jumped to the write head (cursor 2390400 + 2
x 4800 = 2400000, then 115200 = the write head), past the up-chirp of ALPHA's second DISCONNECT copy it had
just found at the end of its window. TNC sweep 7 on this build (90 runs): 90 PASS.

## 2026-12-06: A closing station's retry is no longer held by a peer's resends (BUG-TEARDOWN-GATE-LIVELOCK)

**What broke.** TNC sweep 4, Good 5 dB seed 44 `both`: BRAVO never left the session. ALPHA had all its data,
sent the tone ACK and its DISCONNECT, and both faded at BRAVO. BRAVO resent its last DATA frame every 8.3 s.
ALPHA's DISCONNECT retry came due 8 s later and polled "channel/TX busy" for 14 s until the close ran out of
response windows: one copy in all. Every resend's chirp re-armed ALPHA's provisional air gate, the ceiling of
the longest OFDM turn (12 s and a descriptor), which only decoded structure replaces with the turn's end. A
teardown receiver decodes no DATA (`Control-only RX: invalid control candidate rejected`), so the ceiling
stood, and a resend cycle shorter than it kept the gate armed for good. Older than today's changes.

**What changed.** `StreamingDecoder::boundProvisionalBurstAirGateToFrame`: when the teardown receiver rejects
a candidate whose anchor armed the gate, the gate ends with the frame that anchor heads (one data frame at the
session's codewords, from its training). Only that anchor's gate, only shorter. Carrier sense still holds the
retry while the peer transmits; a peer whose turn is longer than one frame and too weak for carrier sense can
now take one retry (the next comes 8 s later), where before the close could not go out at all.

**Tests.** `StreamingConfig` (`test_control_only_teardown_accepts_control_and_rejects_data_fallback`): the
DATA frame's chirp arms the gate, and once the frame's air is over the gate is too.
**Proof.** e07994f1 plus this change: the test prints an air gate peak of 11.72 s and 0.00 s left once the
frame's air ended; ctest 129/129; the replay corpus decodes the same frame sequence as before in every bundle.
TNC sweep 6 on this build (90 runs): 89 PASS. The FAIL, Good 5 dB seed 45 `bulk_then_short` (BRAVO never heard
the DISCONNECT), does not touch this change (no air gate armed at ALPHA): copy 1 faded (CW0 |llr| 0.2), copy 2
was dropped by BUG-SYNC-CURSOR-ORIGIN-JUMP (fixed in the entry above), copy 3 keyed over BRAVO's backstop ACK
(BUG-CLOSE-RETRY-BLIND-TO-TONE-ACK, open).

## 2026-12-06: A rewound MC-DPSK search walks the audio it held; a listener acts only on an MC-DPSK lock (BUG-MCDPSK-REWIND-SHED, BUG-LISTENER-CONTINUES-FADED-ANCHOR, BUG-HINT-FROM-REWIND)

**What broke.** TNC sweep 3 (the listener change below, 90 runs): 89 PASS. Good 5 dB seed 44 `idle_turns`:
BRAVO never saw the DISCONNECT. Both OFDM copies faded. The listener dropped the first as an OFDM anchor but
not the second: with its LTS pair faded it failed through the stages as a weak MC-DPSK first frame (7.1 s), and
the listener, new since the change below, continued it as a burst at 16-FSK-F (window 3). The robust MC-DPSK
copy 8.1 s later fell in slot 2. When the continuation ended the search went back to the lock, and the
load-shed (backlog cap ~2.6 s) threw the whole span away as compute lag. That second half is older than today:
every MC-DPSK resume "just past the training" (BUG-MCDPSK-FAILED-SPAN-SKIP, 2026-11-24) was undone on
real-time audio whenever the decode had held more than 2.6 s. Its test ran without `setRealTimeAudio`. The
open BUG-MCDPSK-FRAME-AFTER-SHORT-FRAME-LOST (2026-12-01) was the same shed after a DECODED frame's wait.

**What changed.** (1) A hand-back of an MC-DPSK search into a span a decode held protects that span from the
shed: the generic decode tail, the OFDM-anchor drop, the continuation's failed end
(`SyncController::protectFromLoadShedUntilLocked`, the late-descriptor hold, now extend-only). (2)
`StreamingDecoder::setDualListenListener` (set by `ModemEngine::configureListener` and the flip): on the
listener a failed lock continues as a burst, and counts toward the 16-FSK look-ahead, only if its MC-DPSK
training showed (`PingGapNoise::training_visible` at the first stage, `lockIsMcDpskFrameForThisRole`). A
primary is unchanged. (3) The replay corpus caught a side effect of (1): on `wb_dip0` (AWGN dip to 0 dB) the
listener walked back 7-10 s spans, hinted a 9 s old chirp to the OFDM decoder, and the OFDM decoder rebuilt a
faded group from it 4.4 s late (data still complete). A listener lock older than its search's load-shed
horizon sends no chirp hint; no other lock is that old, so hints are as before.

**Tests.** `StreamingMCDPSK`: the listener cases run in real time and in the listener role; new: the DISCONNECT
2 s and 5 s behind an OFDM frame faded past its chirp (noise 10 dB under the frame in place of its LTS pair and
payload), and 1 s behind three of them, decodes within 4 s of its end (the log shows no continuation and the
shed held 7.3 s while the search walked back to it). (A run with each fix switched off was not done: the permission check
refused a script that edited the sources.) BUG-MCDPSK-FRAME-AFTER-SHORT-FRAME-LOST's repro rebuilt with the
CLI (a PING, 0.8 s, a 16-FSK DATA frame, the 16-FSK session receiver): 857045ea loses the DATA at 30 and 3 dB,
the fix decodes it at both.
**Proof.** Final build: ctest 129/129; the `StreamingMCDPSK` listener cases decode 0.11-1.72 s after their end
(three faded frames: 1.72 s); the replay corpus decodes the same frame sequence as 857045ea in every bundle
(`wb_dip0` again too). The build with (1) and (2) but not (3): TNC sweep 4 (90 runs) 89 PASS - the FAIL, Good
5 dB seed 44 `both`, is an older teardown bug (BUG-TEARDOWN-GATE-LIVELOCK, KNOWN_BUGS); GUI race against
857045ea: Good 20 dB seeds 42/45 790/820 bps both arms, AWGN 3 dB 280 both, Good 5 dB seed 44 160 -> 200 bps
(RTOs 16 -> 4). On the final build (finished after the commit): TNC sweep 5 (90 runs) 89 PASS - the FAIL, AWGN
3 dB seed 44 `pingpong`, is an older search-cursor bug (BUG-SYNC-CURSOR-ORIGIN-JUMP); GUI race against 857045ea:
Good 20 dB seed 42 790 -> 800 bps, seed 45 800 -> 860, AWGN 20 820 both, AWGN 3 280 both, Good 5 dB seed 44
110 -> 230 (RTOs 14 -> 8).

## 2026-12-06: A dual-listen listener keeps the 16-FSK look-ahead (BUG-LISTENER-MFSK-LOOKAHEAD-AFTER-TURNOVER)

**What broke.** TNC sweep 2 (857045ea, 90 runs): 89 PASS, one FAIL - AWGN 3 dB seed 44 `pingpong`, the
reply never delivered (240 s timeout). The station that had crossed up to OFDM as the sender heard its
peer on its MC-DPSK listener (16-FSK-F). The peer's TURN_REQUEST retry had stepped it down to 16-FSK, and
after the TURNOVER it sent its data there. Listeners ran with the 16-FSK look-ahead off since 2026-11-24
(BUG-LISTENER-MFSK-LOOKAHEAD-BLIND: "a sender leaving OFDM lands on 16-FSK-F, never on 16-FSK"), so every
copy was cut at the 16-FSK-F span: 9 transmissions, none decoded.

**What changed.** `StreamingDecoder::setMfskLookaheadAllowed` and its member are deleted, with the role
bookkeeping in `ModemEngine::configureListener` and the decoder flip (`modem_mode.cpp`). A listener arms the
look-ahead after two failed MC-DPSK first frames, as a primary does. The exclusion's hazard (OFDM chirp locks
counted as failed first frames) is mostly gone: an OFDM anchor's lock is dropped before the first-frame stages
(`connectedLockIsOfdmAnchor`, earlier today). (The lost-first-frame continuation came with it and failed on a
faded anchor: see the entry above.)

**Tests.** `StreamingMCDPSK`: `runMfskBurstsAtReceiver(MFSK16_FAST)` - three 16-FSK bursts at the
listener's ROBUST_MID rung, the third decodes; `runControlFrameAtListener` asserts that every OFDM frame's
lock before the DISCONNECT was dropped as an anchor (2 and 4 frames) and the DISCONNECT decodes; the
"look-ahead allowed, for reference" arm is now the asserted case.
**Proof.** TNC sweep 3 (90 runs): 89 PASS; the FAIL (Good 5 dB seed 44 `idle_turns`) is the entry above. GUI
race against 857045ea, all PASS: Good 20 dB seed 42 790 -> 870 bps, seed 45 820 -> 800, AWGN 3 dB 280 -> 280,
Good 5 dB seed 44 130 -> 170 (RTOs 11 -> 5).

## 2026-12-06: A rung that cannot carry the session block is refused, never thrown (BUG-MCDPSK-FAST-RUNG-RATE-THROW)

**What broke.** `tools/lowsnr_floor`'s 16-FSK R1/2 case aborted below -12 dB: `turbo: N < K + 12`. 16-FSK-F
sends the session's information block in half the air bits, so at a session rate of R1/2+ it is a code of
rate >= 1. The first-frame retry at every rung, the DATA combiner's tables, the sender's encode and a
rung switch all built it. Automatic sessions (R1/4) never did; a forced MC-DPSK rate crashed the decode
thread.

**What changed.** `fec::turbo::fits(info_bytes, air_bits)` (the bound `tables()` throws on) and
`mcdpsk_frame::carries(cw, rate, mod)`: `encode` refuses, `decode` fails, `McDpskDataCombiner::parityPositions`
returns no table, the encoder logs which rung cannot carry which block, and
`Connection::applyMcDpskTxModulation` stays at its rung.

**Tests.** `MCDPSKFrame`: 16-FSK-F carries R1/4 and R1/3, not R1/2/R2/3/R3/4 (3 and 4 codewords); the
full-length rungs carry every rate; encode refuses and decode fails without a throw. lowsnr_floor's 16-FSK
R1/2 case completes (17/20 at -12 dB). Replay corpus IDENTICAL.

## 2026-12-06: Three tools measure on the peak model they claim; lowsnr_floor --connect keys through ModemEngine (BUG-TOOLS-PEAK-MODEL-UNDONE, BUG-TOOLS-TX-CHAIN-NO-CHIRP-LIFT)

**What broke.** `lowsnr_floor`, `mfsk_proto` and `peak_control_measure`'s floor arm put each burst at the
hardware model's 0.5 peak, and `SimulatedChannel`'s TX normalization (on by default) then rescaled it to
the reference AVERAGE level - the old `--tx-model sim`. A burst's PAPR did not count: the tool said the
h = 0 clip costs MC-DPSK data (the GUI measured +1.7x), and a ModemEngine-keyed CONNECT looked 0.7 dB
worse than a hand-built one because its louder chirp pulled the payload down with the average.

**What changed.** The peak-model tools turn the channel's normalization off; the trap is documented at
`SimulatedChannel::setTxBurstNormalizationEnabled`. `peak_control_measure --mcdpsk-snr` keeps it on by
design (each frame's own SNR, the clip's distortion alone) and says so; its no-op peak rescale is gone
(results unchanged). `lowsnr_floor --connect` keys its PING and CONNECT through
`ModemEngine::transmitPing` / `transmit` (TX filter, control clip, chirp lift).

**Measured** (AWGN, 7.3 Hz): DBPSK CONNECT at -4..0 dB, 40 frames per cell - engine 0/6/24/39/40, the old
hand-built frame 0/3/26/38/39, with its chirp lifted by hand 0/3/28/39/39: the lift changes nothing on the
decode (it raises only the chirp; the bug's "~4 dB pessimistic" was wrong). Data frames, 20 trials,
-14..-2 dB: 16-FSK R1/4 8/20 at -14 and 20/20 from -12; 16-FSK-F 16/20 at -12; DBPSK R1/4 0/20 unclipped
everywhere, 18/20 at -6 with the h = 0 clip; DQPSK 0/20 unclipped, 14/20 at -2 clipped. The tools now agree
with the GUI gate (16-FSK floor -12 dB, peak control's gain).

## 2026-12-06: The build rejects a missing return; the Protocol test that aborted on Linux

**What broke.** CI for 857045ea failed on Linux (Test, Coverage, Sanitizer): `Protocol` aborted.
`test_forced_modulation_selects_its_waveform` ended `PASS(); }` with no `return true;`. Clang ran it (the
macOS runs passed); gcc's code fell off the function. The main push stopped on the failure as designed.

**What changed.** The return. CMakeLists makes the class an error in our code: `-Werror=return-type` (gcc,
clang) and `/we4715` (MSVC), added after the gRPC fetch so third-party sources keep their flags. The whole
tree builds clean with it.

## 2026-12-06: A forced data modulation selects its waveform family (BUG-FORCE-DATA-MOD-QPSK-MCDPSK)

**What broke.** A forced profile skips the adaptive ladder. With no waveform preference the waveform
then came from `negotiateMode`'s SNR pick, and the forced modulation was applied afterwards: on a weak
link `ULTRA_FORCE_DATA_MOD=QPSK` ran "MC-DPSK QPSK", a coherent constellation name on the differential
waveform. OFDM A/Bs using the force were unreliable.

**What changed.** `Connection::negotiateMode(remote_caps, remote_pref, forced_mod)`. The forced
modulation is the CONNECT's, else this station's environment, as for the rung. Where no remote, local
or narrowband preference stands and both stations support the family, a coherent constellation
selects OFDM_CHIRP and DPSK / 16-FSK selects MC-DPSK. `handleConnect` and `acceptCall` both pass it.

**Tests.** CTest `Protocol`, `test_forced_modulation_selects_its_waveform`: QPSK R1/2 forced at -2 dB
negotiates OFDM_CHIRP QPSK on both stations; DQPSK R1/4 forced at 20 dB negotiates MC-DPSK DQPSK. Full
`ctest -LE slow` 129/129; replay corpus IDENTICAL (automatic sessions are unchanged: the rule needs a force).

## 2026-12-06: Dead-code sweep: 38 unused functions and the OFDM differential demappers (cppcheck whole-program)

`cppcheck --enable=unusedFunction` over src, tools and tests (the whole call universe), each hit
re-checked by a word-boundary grep (exactly one reference, the definition). Deleted:
- **Differential demappers**, unused since the OFDM band became coherent-only (2026-12-05): the whole
  section of `ofdm/soft_demap.hpp` (`demapDBPSK`, `demapDQPSK`, `demapD8PSK`, `extractDQPSKIdealPhase`,
  `computeDQPSKPhaseError`, `demapDQPSKCorrected`). MC-DPSK demodulates in its own module.
- **Unused accessors:**
  - `Connection::peerTxReleaseMs`, `ConnectSnrPool::freshestAgeMs`;
  - `SelectiveRepeatARQ::getAckBatchThroughMoreFrag` / `getImmediateOutOfOrderSackEnabled` /
    `getToneBurstPartialSackDelayMs`;
  - `WaveformAgreement::side` / `clearLaunchAck`, `SessionFadingProfile::foldedFrames`;
  - the GUI's `codeRateValue`.
- **TNC test hooks:** the six `ultra_tnc` `ULTRA_TNC_TESTING` hooks (`testTransmitFrame` ...), which no
  test calls.
- **Test helpers:** 26 test helpers nothing calls (test_connection_adaptive, test_protocol, test_rx_authority,
  test_waveform_follow, test_audio_basic).

326 lines. Behaviour-neutral by construction (nothing called them): full `ctest -LE slow`, replay corpus.
Then `cppcheck --enable=style`: `App::onDataReceived` (never called) and the TNC's private
`transmitFrame` / `transmitBurst` / `transmitPing` wrappers (their only callers were the deleted test
hooks); ModemEngine's constructor sets the chirp fields directly instead of through a throwaway
`ChirpConfig`. 35 more lines; `ctest -LE slow` 129/129. The style pass's 112 "unread variable" hits are
mostly values read only in log macros and were left. Three of its condition findings were real dead code:
the tone-ACK table's AWGN 100 ms branch (`kAck100msAwgnEdgeDb`; its measured -6 dB edge plus the margin
is the 50 ms rung's start, so the band was empty, as its comment said: the branch and the constant are
gone, the measurement stays in the comment), an always-true `result.success` after the burst CFO-step
retry's failure return, and an always-empty `dst` in the handshake status line. `ctest -LE slow`
129/129, replay IDENTICAL. Five pairs of adjacent blocks under one unchanged condition were merged
(the latent and EVM group observations, the ARQ abort's generation and epoch bumps, the decoder
reset's physical ring and call bandwidth - the ring's lock still released before the bandwidth -, a
burst member's success bookkeeping, the singleton DATA window and its ACK listen arm).

## 2026-12-06: A connected MC-DPSK decoder drops an OFDM anchor's lock at once (BUG-LISTENER-LOCKS-OFDM-CHIRP)

**What broke.** In a wideband OFDM session the dual-listen MC-DPSK decoder locked every OFDM group-start
anchor, whose dual chirp is the MC-DPSK profile's. It staged toward a CONNECT-sized span (175 104
samples), failed every decode, and fell ~5 s behind live audio, which it then shed. Every TNC
bulk_then_short run showed it, once per station. In that window a robust MC-DPSK frame from the peer (a
follow fallback, a control frame) went unheard.

**What changed.** `StreamingDecoder::connectedLockIsOfdmAnchor`: on a connected MC-DPSK decoder's first
slice after a lock, the PING verdict's OFDM-anchor test (INV-PING-SPECTRAL-001 item 6). An LTS pair at
the training start with no MC-DPSK training showing is an anchor: the lock is dropped and the search
resumes (`advancePastFalseOFDMLock`). A real MC-DPSK frame shows its training and never runs the pair
test (1e-3 on noise). The PING window's sizes now come from the profile's symbol length for every
MC-DPSK lock, not only the idle PING verdict's (they defaulted to 512 samples where nothing read them).

**Tests.**
- CTest `StreamingMCDPSK`, `runConnectedMcDpskDropsOfdmAnchor`: the listener-configured decoder drops the
  anchor's lock and decodes a robust ACK 1 s later. Without the drop the lock stays; the synchronous test
  never falls behind real time, so the shed itself is measured on the TNC.
- Full `ctest -LE slow` 129/129; replay corpus IDENTICAL.
- TNC bulk_then_short at AWGN 10 and ITU Good 10, seeds 42/43 (8299427b against this): every run PASS in both arms. The listener's two sheds per run (one per station) went from 4.9-5.1 s to 0.5 s each (the first slice the verdict needs); 5-6 anchor locks dropped per run; run times equal (67-110 s against 68-104 s).

## 2026-12-06: The decoder's audio waits run on one audio clock (BUG-DECODER-WALL-CLOCK-GATES)

**What was wrong.** Three StreamingDecoder gates that wait for AUDIO ran on `steady_clock`:
- the burst group timeout;
- a late-joined group's member silence;
- the turbo chase-combining same-reception window (3 s).

Live, wall time is audio time. `ultra_replay` feeds audio 15-25x faster, so in replay these gates
practically never fired, and the replay corpus's proof of neutrality depended on CPU speed for any change
near them.

**What changed.** `StreamingDecoder::audioClockSamples()` returns `lifetime_fed_` (samples ever fed, never
reset, under the ring mutex), and `audioClockMs()` converts a span of it. The three gates keep their
budgets and run on it: `burst_start_fed_`, `late_join_last_frame_fed_`, `turbo_harq_last_fed_`.
`expireBurstTimeoutForTesting` moves the start an hour of audio back. Two waits stay on wall time because
they are about the CPU and the feed:
- the burst drain's 30 ms yield;
- `mcBurstAudioStalled`, which detects a stopped feed, the one thing an audio clock cannot see.

**Tests.** Full `ctest -LE slow` 129/129 (StreamingConfig's timeout fixture included). Replay corpus
IDENTICAL: no bundle reaches these gates. GUI A/B (8299427b against this, 4 KB, --cfo-hz 7.3): Good 5
s43 93 / 88 s, Good 20 s42 49 / 46, AWGN 20 s42 38 / 38, 500 Hz Good 10 s42 133 / 133, Moderate 15 s43
44 / 44, all PASS, no group timeout or late-join in either arm.

## 2026-12-06: first contact weighs the PING window against a payload at the frame's own level (BUG-PING-FIRST-CONTACT-NOISE-QUANTILE)

**What broke.** `tools/tnc_scenario.py --scenario bw_switch --seed 45` (AWGN 10, ALPHA on BW500 calling a
default-bandwidth BRAVO): BRAVO did not answer the first 500 Hz PING and the call cost one PING cycle
(connect 40.5 s against 18.1 s on the other seeds). The PING check read `dpsk_x=27.0 thr=26.1`: the
window's DPSK statistic just over the noise arm's 1e-3 quantile, so the window read as a payload, the
silence path (in-band ratio 0.468 < 0.5) was blocked by that concentration, and the decoder waited for a
CONNECT that never came.

**Mechanism (traced, per-slot powers logged on a debug build of the same seed).** Not a geometry
mismatch. Both detections were the 500 Hz dual-listen detector's own (`expected=52800` = the 1000 ms
narrowband chirp + 100 ms gap; `gap_error=1402` = 2 x 96 samples/Hz x 7.3 Hz, the true dial offset), and
the window placed from it holds only noise: no chirp, no reference-symbol tail (window RMS = the noise's,
0.10-0.11, against 0.20-0.22 in the training). Its four symbols' carrier-over-noise-bin ratios read 0.91,
1.50, 6.93 and 4.83 (p 0.54, 0.25, 0.0016, 0.0076: X = 26.6), a 1e-3 noise realization. It recurs on
every run of that seed because OTASim's seeded noise puts the same samples in the window (X 27.0 in the
coordinator's run, 26.6 in each of mine); the other nine seeds read X 3.0-17.6. On the bench, a
default-bandwidth receiver hearing 500 Hz PINGs (`--narrow --rx-wide`, AWGN 6 / 10 / 15 dB and ITU Good
10 dB, 40-60 PINGs per cell) read X with mean 7.8-8.5 (chi-square(8): 8), max 19.8, and answered 300 /
300. So the verdict met its design: at first contact it loses one PING in a thousand to the noise
quantile. The 9205ddd8 RMS test does not pay that on stationary noise, where its window level never
trips.

**Fix (INV-PING-SPECTRAL-001 item 7, `ping_gap_spectral::evaluate`).** At first contact (no PONG sent
and no own PING keyed, so no CONNECT can be on the air: the `!connect_plausible` branch of
`pingVerdictBeforeDecodeAllowed`), "payload" means a payload of THIS frame. Its symbols are symbols like
the training's: the same carriers, the same level and the same slot alignment. So the window's DPSK
statistic under that hypothesis is a sum of k draws from the distribution that the n = 9 training
symbols' margin-attenuated Fisher terms sample, the same terms the informative test already uses. The
DPSK threshold rises to that sum's lower 1e-3 prediction bound, never below the bare quantile:
k m - t_{n-1}(1e-3) s sqrt(k + k^2 / n), with (m, s) the terms' mean and standard deviation and Student's
t for a variance estimated from n terms. A window over the noise quantile but under every reading a
payload of this frame would give is noise at first contact.
- Untouched: after a PONG or the station's own PING (a CONNECT that faded under its training must still
  be decoded first), the 16-FSK, OFDM-anchor and broadband tests, and the silence path.
- In seed 45 the bound reads 76.5 (training_x 103.3) and the PING is answered at the window: connect
  18.2 s.
- Under a weak training the bound falls under the bare quantile and nothing changes.
- The normal-model bound with the plain z quantile was tried first and lost ~1.5 % of payloads 3 dB
  under their training (the 9-term variance estimate); the prediction bound (t, sqrt(k + k^2/n)) loses
  none beyond the bare test's own misses.

The three directions in the request do not apply. The PING verdict already used the narrowband
detector's lock, positions and window geometry. Its gap error is that geometry's CFO signature, not a
mismatch. The window holds no chirp to excise.

**Tests.** `PingGapSpectral` (the prediction bound and its first-contact verdict), `StreamingFramePolicy`
(`pingVerdictBeforeDecodeAllowed` takes `gap_is_noise_first_contact` only without a plausible CONNECT).
`tools/ping_verdict_bench` prints `fc_thr`. Bench matrix (base 8d15059f / main 9c2a0db9 / fix, every bed,
bandwidth, frame and SNR of the PING verdict, 20-30 trials per cell): 639 cells compared, 3 differ, all
better, none worse. bw_switch first 500 Hz PING answered 10/10 (main 9/10). GUI handshake A/B (abe7f019 against the fix,
--cfo-hz 7.3, 2 KB): AWGN 0 wideband s42/s43, 500 Hz AWGN 0 s42/s43, 80 m QRN bed 3 dB s45-47, all PASS
in both arms with equal PONG and connect times. The one exception, 500 Hz s42 (21.5 against 28.4 s), is
the fast first-CONNECT draw (A's fast frame, B's robust one; the PONG at 14.2 s in both), not the verdict.

## 2026-12-06: R25 - the Poor fading class is deleted (unreachable since INV-FADING-CLASS-001)

**Why dead.** Since the fading class rule, no production input reaches the Poor class (index >= 1.10):
the index alone classes AWGN or Good, and the coherence verdict reaches only Good or Moderate. The
500 Hz connect pick had its own guard, "Poor fading (which the narrowband index can still flag
through time variation) keeps the R1/4 floor". Measured now (`LOW_NARROW=1 tools/lowsnr_floor
--connect`, the 4-carrier 500 Hz CONNECT, 40 frames per cell, 0-25 dB): AWGN 0.01-0.04, ITU Good
0.37-0.43, Moderate 0.50-0.56, Poor 0.54-0.56 (sd 0.06-0.08). The guard at 1.10 sat about seven sd
above Poor and never fired.

**Deleted.** `kFadingModerateMax`, `ChannelClassification::POOR`, `kOFDMEntryFloorPoorDb` and its
routing guards (`selectCoherentOFDM`, `selectNarrowCoherentOFDM`, `recommendWaveformAndRate`),
`kPoorHFDesignDopplerHz`, the POOR cases of the MC-DPSK ladder, `kFadingCenterGood` /
`kFadingCenterModerate` (`kFadingGoodMax` is the literal 0.76, documented as the boundary between the
coherence representatives), and the GUI's Poor labels. `fadingToQuality` now reads
`fadingLabel(fadingIndexClassInput(x))`, so the MODE_CHANGE log labels a raw reading as the selector
classes it. `tools/lowsnr_floor --connect` takes `LOW_NARROW=1`.

**Tests.** `ConnectionPolicy` / `WaveformPolicy`: the Poor checks are gone or now assert "no Poor
class". Behaviour-neutral by construction: no production input reaches the deleted branches.

## 2026-12-06: The fading index classes AWGN or fading; Moderate is the coherence verdict's (BUG-FOLLOW-STAYS-MCDPSK-ON-GOOD-10DB, INV-FADING-CLASS-001)

**What broke.** TNC sweep on ea23b77d, ITU Good 5 dB seed 42, bulk_then_short. The CONNECT met a fade
and decoded only as the 16-FSK retry, reading -4.3 dB with a fading index of 0.99. That one reading
classed the channel Moderate (0.86 after the entry shrinkage, boundary 0.76). MC-DPSK session frames
publish no fading, so every follow pick for the next 590 s classified on it. The Moderate floor (14 dB)
kept the session on 16-FSK-F / DQPSK through burst selections of 1-10 dB: 3.3 of 6 KB moved in 600 s.

**Measured.** `tools/lowsnr_floor --connect` now prints the handshake fading reading as mean +- sd.
40 frames per cell at -4..20 dB, 7.3 Hz:

| index | AWGN | ITU Good | ITU Moderate | ITU Poor |
|---|---|---|---|---|
| 16-FSK | 0.06-0.08 | 0.47-0.64, sd 0.15-0.24 | 0.58-0.68, sd 0.10-0.20 | 0.60-0.71 |
| DBPSK | 0.08-0.13 | 0.39-0.53, sd 0.12-0.15 | 0.48-0.57, sd 0.07-0.13 | 0.50-0.57 |

The index separates AWGN from fading and nothing else. The 0.76 boundary is the midpoint of July
centers (Good 0.62, Moderate 0.90) that no current estimator reproduces. The OFDM index already read
Good, Moderate and Poor alike (medians 0.27-0.30). A reading above 0.76 is the upper tail of any fading
channel: about a quarter of single 16-FSK readings on Good.

**What changed.**
- `connection_policy::fadingIndexClassInput`: an index reading at or above `kFadingGoodMax` enters the
  class-keyed decisions as the representative Good channel (0.40). It is applied in
  `entryClassificationFadingIndex` (the connect pick, the MODE_CHANGE path, the follow) and in
  `coherenceAdjustedFadingIndex` (rate, codewords per frame, retransmission trough pacing).
- `coherenceAdjustedFadingIndex`: AWGN by fade depth; on a fading channel the confident coherence
  verdict (Good or Moderate); otherwise the index alone, which says Good at most.
- The connect pick's Moderate saturation bound (a data-aided reading >= 6.5 dB lifted to the Moderate
  floor) is unreachable and deleted. The Good class's affine basis takes the saturated MPM@20 reading
  (7.7) to ~18.7 dB, past what the bound guaranteed (14.5).
- The waveform_selection.hpp comment on the class centers now says the July centers belong to the old
  estimator. REMOVAL_BACKLOG R25 queues the Poor branches and the stale centers.

**Tests.** `ConnectionPolicy`: `test_fading_index_classes` (replaces the saturation-bound test), the
trough-pacing fallback (an index of 0.85 or 1.50 without a verdict paces as Good; Moderate pacing comes
from a confident-Moderate verdict), and the trough suppression pool on the Good class. `WaveformPolicy`
and `ConnectionAdaptive` unchanged and passing.

**A/B** (A = 4153c7fe, B = 2d879d2b, --cfo-hz 7.3, 2 KB wideband; TNC bulk_then_short Good 5 dB):
- **Where the rule fired**, B classed a high reading Good where A classed it Moderate:
  - GUI Good 2 s45: A raw 0.95 -> Moderate, Robust-Mid, 16 Moderate follow picks, ended on DQPSK
    (401 s, 50 bps); B raw 0.98 -> Good, OFDM (142 s, 170 bps), 2.8x.
  - TNC Good 5 s42, the reproduction: B raw 0.98 -> Good, the follow crossed up (163 s against A's
    288 s; this time A's reading was 0.79 -> Good).
- **Everywhere else** both arms made the same class decisions, so the rule did not fire:
  - GUI Good 0 s42-44 and Good 2 s42-44;
  - Moderate 10 s43 and Moderate 15 s42 (both arms classed them Good, as the measurement predicted);
  - TNC s43-45;
  - the Moderate 10 s42 / s44 reruns (55 / 55 s, 44 / 42 s).

  The gaps there run both ways (Good 2 s44 115 vs 176 s, TNC s44 245 vs 292 s against Good 2 s42
  428 vs 343 s, TNC s43 418 vs 288 s): the Good 0-5 dB fading spread, not attributed.
- **Full `ctest -LE slow`:** 129/129 pass. **Replay corpus:** IDENTICAL.

## 2026-12-06: A 500 Hz CONNECT retry stays on 500 Hz, and a half-open 500 Hz responder hears it (BUG-NARROW-CONNECT-RETRY-WIDEBAND)

**What broke.** TNC sweep on ea23b77d, ITU Good 5 dB seed 43, bw_switch: the 500 Hz call never connected. BRAVO answered the first CONNECT and entered the OFDM_NARROW session; ALPHA missed the CONNECT_ACK and retried three times. Two defects:
- Every retry was a wideband 16-FSK frame: 232 704 samples against the 280 704-sample 500 Hz CONNECT. The encoder judged and built the M-FSK handshake frame on `mc_dpsk_config_`, the wideband profile. `handshake_mfsk::fits` rejects the 4-carrier 500 Hz profile, but it was never asked. This has been so since 2224ed1e (2026-11-22).
- BRAVO, already in the 500 Hz session, would not have heard a narrowband retry either. A 500 Hz session's anchor chirp is 500 ms and the 500 Hz handshake chirp 1 s, so the session decoder never found it. On wideband the two waveforms share one chirp, which is how the wideband half-open fallback works (INV-HANDSHAKE-HALFOPEN-001).

**What changed.**
- `StreamingEncoder::encodeFrame` judges and builds the 16-FSK frame on its MC-DPSK waveform's profile. A 500 Hz retry is the 500 Hz DBPSK CONNECT again; wideband frames are byte-identical (the M-FSK path does not read `bits_per_symbol`, the one field the waveform's profile adds).
- `ModemEngine::transmit` logs "as the M-FSK handshake frame" only when the encoder sent one.
- The close grace's idle receiver now serves two reasons (`setIdleReceiveReason`; private members renamed `idle_rx_*`, `configureIdleReceiver`, `onIdleReceiverFrame`, `processIdleReceiver`, `start/stopRxIdleThread`). The new reason is a half-open 500 Hz responder:
  - `Connection::awaitingConnectAckConfirmation()`: connected, not the initiator, the CONNECT_ACK still cached.
  - On an OFDM_NARROW session, `StationCore::tick` turns on `ModemEngine::setHalfOpenReceive`. The receiver delivers a CONNECT it decodes, and the connection replays the cached ACK (once per transmission, as before).

**Tests.**
- CTest `CallBandwidth`, new `connectRetryStaysOnTheCallBandwidth`:
  - a 500 Hz caller's retry is narrowband audio, the same length as its first CONNECT;
  - a wideband caller's retry is wideband;
  - a half-open 500 Hz StationCore station replays its CONNECT_ACK on 500 Hz and stays in the session. This check failed with the encoder fix alone.
- Also passing: `CloseGracePing`, `CloseGracePingBench`, `StreamingMCDPSK`, `ConnectionAdaptive`, `DualListenEngine`, `UltraTncSimAudio`, `EngineConcurrency`, `CliLoopback`, `PingDetector`, `WaveformAgreement`, `DataTurn`.
- Replay corpus: identical on all 32 bundles.
- TNC bw_switch, Good 5 dB, seeds 42-49 (a 500 Hz call, a message, close, then a wideband call), A = ea23b77d against B = 4153c7fe: A 7/8 PASS (s43 half-open: 180 s timeout), B 8/8 PASS (s43 connects at 63.8 s on the replayed ACK). Total time per seed is 23-53 s shorter in B. Most of that comes from the close-grace PING fix between the arms (the wideband call after the 500 Hz session), not from this change. 500 Hz connect times are equal on 6 seeds. On s45, B's first CONNECT was the short fast frame (the PONG read with margin) and failed; the 500 Hz retry connected at 67 s. A's first CONNECT there was the robust frame (28 s). The fast-frame choice follows the PONG reading's fading, not this change.
- GUI 500 Hz race (IF filter 1250-1750, 7.3 Hz, 2 KB, b528dd5f against 4153c7fe): 7/7 PASS both arms. Connect times are equal in 6 cases. No retry happened there; the half-open receiver started at the CONNECT_ACK and stopped at confirmation. In Good 5 s45 B's first CONNECT was again the fast frame and failed (63 s against 25 s). The fast-frame choice reads the operator SNR display at the PONG against 6 dB, a path this change does not touch. Goodput is within the 500 Hz fading spread (Good 2 B ahead on 3 seeds, Good 5 A ahead on 2), not attributed.

## 2026-12-06: CloseGracePing's bench half moves out of the sanitizer job

**What broke.** The Linux ASan/UBSan job has a 60-minute limit. It timed out on two CI runs (9c2a0db9 push, 80bd1387 dispatch) and passed a third at 47 minutes. `CloseGracePing` started last, took 1570 s under ASan and was still running when the job was cancelled. About 85 % of its time goes to the bench half: 160 fresh `ModemEngine` receivers over 3.5 s of noisy audio each.

**What changed.** `tests/test_close_grace_ping.cpp` now takes `--bench`. There are two CTest entries:
- `CloseGracePing`: the three StationCore station scenarios, as before.
- `CloseGracePingBench`: the low-SNR DISCONNECT and PING bench, labeled `slow`.

The sanitizer job skips the `slow` label, as it already does for the other Monte-Carlo gates. The Release test jobs on Linux, macOS and Windows still run the bench in full. The grace gate's code still runs under ASan in the station half.

**Test.** `ctest -R CloseGracePing` locally: both entries pass. CI: the sanitizer job finished in time.

## 2026-12-06: GUI proof for the MC-DPSK CFO step fix (now 1c83a4c5)

A 4 Hz dial step on a connected MC-DPSK link at 1 dB no longer costs anything: 230-294 s with 5-9 retransmission timeouts -> 150-152 s with none, the no-step time, for steps up and down. Good 0 with a step: 344 / 244 -> 283 / 234 s. 16-FSK at -10 dB: unchanged. In the no-step controls the new code never ran.

## 2026-12-06: GUI proof for the close-grace PING fix (now 00ca6d58)

The first PING now listens before it keys. Connect times on the GUI gate are unchanged across clean, fading, -10 dB, QRN and 500 Hz cases; ITU Good -3 connected faster (68.6 -> 35.8 s). TNC: the redial after a remote DISCONNECT drops from 38-44 s to ~20 s, and a wideband call after a 500 Hz session from ~87 s to ~17 s.

Found on the way: a wideband station sometimes misses a 500 Hz caller's first PING. Its wideband detector locks the narrowband chirp with a 1402-sample gap error, and the spectral verdict reads the misplaced window as a payload (dpsk_x 27.0 against thr 26.1). Logged as BUG-PING-NARROW-CALL-WINDOW-MISPLACED; a fix is in progress.

## 2026-12-06: An MC-DPSK CFO step is proven by the frame that failed (BUG-MCDPSK-CFO-STEP-INSIDE-PHANTOM-BOUND, INV-CFO-007)

**What broke.** GUI gate, AWGN, 1 KB, `--cfo-hz 7.3 --cfo-step 40:11.3` against the same runs with
no step (main 4388e0b5): at 1 dB (DQPSK R1/4) 151 -> 228 s (1 RTO) on seed 42 and 151 -> 274 s
(2 RTOs) on seed 43, +50-80 %; at -10 dB (16-FSK) harmless. After the step every chirp read 11.3 Hz
and the receiver logged `CFO sanity: measured=11.3, known=7.3, corr=0.77, diff=4.0 > 1.0, using
known` for the rest of the session: DQPSK burst frames were lost (`compact burst frame 2 lost`), the
receiver commanded 16-FSK-F, and the transfer limped on at the lower rung.

**Root cause (code, ea23b77d).**
- A connected receiver clamps every chirp more than 1 Hz from its reference to the reference, at any
  correlation (`signal_policy::limitConnectedCFODrift`, `signal_policy.hpp:364`, called from
  `CFOTracker::seedFromChirp`, `cfo_tracker.cpp:45`).
- The step rule acts only BEYOND the 4.8 Hz wideband phantom bound (`cfo_tracker.cpp:48`), and so
  did the MC-DPSK re-demodulation at a frame's own chirp (`streaming_mcdpsk_decode.cpp:522`,
  compact first frame only).
- MC-DPSK has no LTS stage to correct the held value; the session median outvotes it only with
  three chirps at the 0.85 trust correlation, and on air chirps lock at 0.36-0.6. The demodulator
  discards the training's own CFO reading when a chirp was found (`multi_carrier_dpsk.cpp:1167`).
- Burst continuation frames (`continueMCDPSKCompactBurst`, `:789`) and control frames
  (`decodeMcDpskFrameAtOtherRung`, `:115/:130`) only ever ran at the held value.
- So a 1-4.8 Hz step stayed held for the session: 4 Hz costs DQPSK ~2.5 dB (15-61 deg of phase
  per symbol on the 512-2048-sample symbols).

**Fix (the OFDM rule of e44be0f0, for MC-DPSK's own reading).** A connected MC-DPSK frame that
FAILS at the held CFO is demodulated once more at its own dual chirp's reading whenever the tracker
did not take that reading (clamped inside the bound, or held beyond it); a CRC pass there proves the
step (`adoptCrcProvenCfoStep` -> `CFOTracker::adoptDecodedStep`: measurement and session reference).
- Hypothesis: `sync_cfo_step_hypothesis_hz_`, set at sync (`streaming_sync_acquisition.cpp`) from a
  dual-chirp reading the seed did not return (a structure / warm-LTS sync reports the CFO it
  searched at and never makes one); `mcDpskCfoStepHypothesisHz` offers it to an MC-DPSK frame
  running at another CFO. No threshold of its own: the clamp's decision is the test.
- Sites: the compact first frame (`decodeMcDpskCompactFirstFrame`: asked once the slice holds the
  configured rung's whole frame - before that the held attempt proved nothing - then each rung once
  per frame whatever the slice stage, `mc_step_tried_rungs_`; replaces the beyond-the-bound-only
  retry), a
  control frame (`decodeMcDpskFrameAtOtherRung`: its header searched at each rung once per frame at
  the reading, at the full-span stage after the compact decode failed too - never on an early slice
  where a DATA frame may still decode at the held value; the step adopted only when `decodeFrame`
  then passes), and every burst continuation
  frame (`retryMcDpskContinuationAtCfoStep`: the frame demodulated again from the continuation state
  it started from - `MultiCarrierDPSKDemodulator::ContinuationState`: the differential reference
  and the mix's phase; only the mix's slope changes, one symbol transition keeps the old error - at
  its burst's chirp reading; a failed retry restores the state after the first attempt). The
  dual-listen listener runs the same code. The up-step margin test runs at the CFO the frame decoded
  at. A frame that decoded never asks; no rung or narrowband branch.
- The training's CFO reading is not a hypothesis: measured (lowsnr_floor, DQPSK, 4 Hz step, 10
  trials) its error is mean +0.5..+0.9 Hz, RMS 2.1 / 1.4 / 0.95 Hz at AWGN -3 / 0 / 3 dB (and
  -3.6..17 Hz on ITU Good -3 dB in the GUI), while every burst's chirp read 11.30 Hz.
- `tools/lowsnr_floor --held-cfo HZ --burst N --seed-base S` (the connected decoder holds HZ as the
  session's measured CFO while the channel's CFO is `--cfo`; N-frame bursts; a `# cfo_step` stderr
  summary).

**Measured** (lowsnr_floor, the gate's scale: 0.5-peak TX, band-limited noise, blanker; held 7.3 Hz,
channel 7.3 + step, 3-frame bursts, 12 seeds per cell = 36 frames; frames decoded, base -> fix):

```
16FSK-F awgn (SNR dB: -5 -3 -1 1 3), frames of 36, base -> fix
  +0 Hz: 36  36  36  36  36   (fix: 0 hypothesis demods, 0 steps adopted)
  +2 Hz: 36  36  36  36  36   (fix: 0 hypothesis demods, 0 steps adopted)
  +3 Hz: 36  36  36  36  36   (fix: 0 hypothesis demods, 0 steps adopted)
  +4 Hz: 36  36  36  36  36   (fix: 0 hypothesis demods, 0 steps adopted)
  +6 Hz: 36  36  36  36  36   (fix: 0 hypothesis demods, 0 steps adopted)

16FSK-F good (SNR dB: -3 0 3 6), frames of 36, base -> fix
  +0 Hz: 35  36  36  36   (fix: 0 hypothesis demods, 0 steps adopted)
  +2 Hz: 34->35  36  36  36   (fix: 3 hypothesis demods, 1 steps adopted)
  +3 Hz: 35  36  36  36   (fix: 2 hypothesis demods, 0 steps adopted)
  +4 Hz: 35  36  36  36   (fix: 2 hypothesis demods, 0 steps adopted)
  +6 Hz: 33->34  36  36  36   (fix: 4 hypothesis demods, 1 steps adopted)

DBPSK awgn (SNR dB: -5 -3 -1 1 3), frames of 36, base -> fix
  +0 Hz: 36  36  36  36  36   (fix: 0 hypothesis demods, 0 steps adopted)
  +2 Hz: 36  36  36  36  36   (fix: 0 hypothesis demods, 0 steps adopted)
  +3 Hz: 36  36  36  36  36   (fix: 0 hypothesis demods, 0 steps adopted)
  +4 Hz: 36  36  36  36  36   (fix: 0 hypothesis demods, 0 steps adopted)
  +6 Hz: 36  36  36  36  36   (fix: 0 hypothesis demods, 0 steps adopted)

DBPSK good (SNR dB: -3 0 3 6), frames of 36, base -> fix
  +0 Hz: 31  35  36  36   (fix: 1 hypothesis demods, 0 steps adopted)
  +2 Hz: 30  36  36  36   (fix: 8 hypothesis demods, 0 steps adopted)
  +3 Hz: 31  36  36  36   (fix: 6 hypothesis demods, 0 steps adopted)
  +4 Hz: 28->29  35->36  36  36   (fix: 12 hypothesis demods, 2 steps adopted)
  +6 Hz: 27->30  34->36  36  36   (fix: 14 hypothesis demods, 5 steps adopted)

DQPSK awgn (SNR dB: -5 -3 -1 1 3), frames of 36, base -> fix
  +0 Hz: 11  36  36  36  36   (fix: 0 hypothesis demods, 0 steps adopted)
  +2 Hz: 0->13  36  36  36  36   (fix: 28 hypothesis demods, 8 steps adopted)
  +3 Hz: 0->12  35->36  36  36  36   (fix: 32 hypothesis demods, 9 steps adopted)
  +4 Hz: 0->12  1->36  36  36  36   (fix: 50 hypothesis demods, 18 steps adopted)
  +6 Hz: 7->10  36  36  36  36   (fix: 86 hypothesis demods, 55 steps adopted)

DQPSK good (SNR dB: -3 0 3 6), frames of 36, base -> fix
  +0 Hz: 13->14  21  34  36   (fix: 5 hypothesis demods, 1 steps adopted)
  +2 Hz: 11->16  19->22  34  36   (fix: 43 hypothesis demods, 5 steps adopted)
  +3 Hz: 9->17  16->23  34  36   (fix: 45 hypothesis demods, 10 steps adopted)
  +4 Hz: 1->15  12->24  33->34  35->36   (fix: 46 hypothesis demods, 16 steps adopted)
  +6 Hz: 13->17  20->22  33->34  34->36   (fix: 69 hypothesis demods, 44 steps adopted)
```

- DQPSK, the rung the GUI case lost: AWGN -5 dB with a 2-4 Hz step 0 -> 12-13 of 36 (no-step
  reference 11), -3 dB at 4 Hz 1 -> 36; ITU Good -3 dB 1-11 -> 15-17 and 0 dB 12-19 -> 22-24 (no-step
  reference 13 / 21: on a fade the chirp's reading can serve a frame better than the held value).
  Beyond the bound (+6 Hz, where the base already retried the first frame): continuation frames now
  follow too, AWGN -5 dB 7 -> 10, Good -3 dB 13 -> 17.
- DBPSK and 16-FSK-F decode through a 2-6 Hz step on AWGN at every SNR (36 of 36 in both arms) and
  no hypothesis was demodulated: a frame that decodes never pays. On Good the few frames they lose
  at -3 dB: DBPSK +4 / +6 Hz 28 -> 29, 27 -> 30; 16-FSK-F +2 / +6 Hz 34 -> 35, 33 -> 34.
- No step: identical on AWGN (no hypothesis); on Good one step adopted from a chirp phantom in 48
  DQPSK trials (13 -> 14 frames at -3 dB), DBPSK / 16-FSK-F identical.
- No cell anywhere decoded fewer frames with the fix (30 paired cells x 4-5 SNRs).
- Compare regions, not dB values: the harness's -5..-3 dB is where DQPSK sits at its threshold, as
  the GUI's 1 dB session did (its frames read -4.5..-5.7 dB data-aided); above it a 4 Hz step costs
  DQPSK ~2.5 dB of margin and the frames still decode in both arms.

**Replay corpus** (`tools/replay_corpus.sh`, 32 bundles incl. mc_awgn-5 and mc_good-3_cfo7): identical to base, every bundle the same frame sequence; no CFO-step hypothesis fires in the mc_* bundles (none carries a step).

**CTest** (`-E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`): 133/133.

**Tests.** CTest `MCDPSKCfoStep` (DQPSK 3-frame bursts at -3 dB, 3 seeds: a 4 Hz step decodes 3/3
with the step adopted, tracked and reference 11.30 Hz; no step -> no re-decode; the payload
silenced -> the hypothesis tried and failed, the held 7.30 Hz kept; a 0.5 Hz offset whose chirp
reading the tracker took -> no re-decode; DBPSK frames that decode through the step at 0 dB -> no
re-decode, no step). GUI race: pending (operator).

## 2026-12-06: the triage's ten measurements (GUI, ~90 runs on main 4388e0b5)

**Closed on their own settle rules:**
- BUG-OFDM-FLOOR-STAYS-MCDPSK: AWGN 3, 5 seeds; never stuck on MC-DPSK.
- BUG-FOLLOW-UPCROSS-FLAPS-ON-MODERATE: Moderate 16, 10 runs; one crossing in total.
- BUG-RIG-LOW-CARRIERS-OUTSIDE-SSB-FILTER: AWGN 20/25 behind 300-2700 and 350-2950 IF filters; 2880 bps on every run, as with no filter.
- BUG-DESC-LOSS-UNPROVEN-HOLD: 10 seeds, max 1.14x the median.
- BUG-MCDPSK-PEAK-CONTROL-NO-GAIN: refuted; peak control is ~1.7x faster on MC-DPSK at 0-1 dB.
- BUG-LISTENER-DATA-AIDED-OVERREAD: not reproduced in 4 seeds.
- BUG-LATENT-CLASS-SPACING: Moderate 20, mean 2266 bps on the peak-limited TX, no craters.

**Still open:**
- BUG-FOLLOW-UPCROSS-FADING-COINFLIP: P3; the symptom is gone, the design item stays.
- BUG-HOP-DESCRIPTOR-DROPS-WARM-TIMING: P3; 2 of 8 runs lost one first burst.

**Raised:** BUG-MCDPSK-CFO-STEP-INSIDE-PHANTOM-BOUND, P4 -> P2. A +4 Hz step costs MC-DPSK DQPSK at 1 dB 50-80 % (151 -> 228 / 274 s); at -10 dB it is harmless.

## 2026-12-06: proof for the four triage fixes (9f707ed5, 663b466e, 93467c71, 934a09a1)

- **TNC:** the new `bw_switch` scenario FAILs before (sessions OFDM-NARROW / OFDM-NARROW) and PASSes after (OFDM-NARROW / OFDM-CHIRP). `cancel`, `reconnect` and `abort` PASS.
- **ctest:** full suite 141/141, the TNC tests included.
- **Replay:** identical except the three bundles whose recorded ACKs echo epoch 1-2, the predicted effect of the tone-ACK CRC change (a wire change).
- **GUI A/B (--cfo-hz 7.3):** even on every case: AWGN 3 / 20, Good 5 x5 seeds (seed 44 three times), Good 10, 500 Hz Good 10, AWGN -5, Good -3.
- **Found on the way:** BUG-DISCONNECT-GRACE-DEAF-TO-PING. After a remote DISCONNECT the responder ignores PINGs for the whole teardown grace: 21.6 s wideband, ~69 s at 500 Hz. The TNC `reconnect` scenario's second connect takes 44 s against 11 s for the first.

## 2026-12-06: the close grace hears PINGs, and a call's first PING listens before it keys (BUG-DISCONNECT-GRACE-DEAF-TO-PING)

**What was broken.** After the peer's DISCONNECT a station stays in the session for a grace (23.6 s
wideband, 71.8 s after a 500 Hz session) so that a peer which missed the DISCONNECT ACK can repeat its
DISCONNECT and be answered. A caller that redialled inside it - a mail client connects once per
exchange - went unanswered for the whole grace and then waited out a PING retry (TNC reconnect, AWGN
10 dB: second connect 38-44 s against 11.3 s for the first; bw_switch, a wideband call after a 500 Hz
session: 86-90 s). Two causes:
1. **The grace was deaf to PINGs.** StationCore holds the modem in control-only receive on the session's
   waveform for the grace (OFDM_CHIRP + its MC-DPSK listener, OFDM_NARROW, or connected MC-DPSK). A PING
   is detected only by a disconnected MC-DPSK decoder (`StreamingDecoder::preparePingWindow`,
   `streaming_ofdm_decode.cpp:784`: `allow_ping_detection = !connected_ && mode_ == MC_DPSK`), and
   `Connection::onPongReceived` answers a PING only while DISCONNECTED (`connection_handlers.cpp:41-55`).
   No decoder in the grace could hear a PING, and the connection would not have answered one.
2. **The redial's first PING was keyed without listening.** `Connection::connect` keyed the first PING at
   once (`connection_session.cpp:58-63`; only the retries listen first, BUG-SIMULTANEOUS-PING-LOCKSTEP).
   A closer that took the first DISCONNECT ACK and redialled 3 s later keyed its PING over the responder's
   second proactive ACK copy (TNC reconnect seed 42: BRAVO's copy on the air 22.8-24.2 s, ALPHA's PING
   from 23.9 s): the responder, half-duplex, lost ~75 % of the up-chirp. With cause 1 fixed alone the
   PING was still never acquired (reconnect seed 42: 40.8 s; bw_switch 38.5 s, its second PING answered
   in the grace).

**What changed.**
- **The close grace's idle receiver** (INV-CLOSE-GRACE-PING-001). While a close grace runs
  (`Connection::closeGraceActive`: the peer's DISCONNECT is in hand - the responder's grace or a crossed
  close's), `StationCore::tick` runs `ModemEngine::setCloseGraceReceive(true)`: a third StreamingDecoder
  configured as the idle receiver a session's end leaves (disconnected MC-DPSK on the engine's profile,
  DQPSK R1/4, the wideband chirp with the 500 Hz one as its dual listen, a new handshake era:
  `beginIdleEra`), fed the same audio on its own decode thread (created at the first grace, kept for the
  engine's life, fed only while active; reset on the echo clear like any MC-DPSK decoder; driven by
  `processRxBuffer` in synchronous mode). The session's control-only decoders are untouched, so a
  repeated DISCONNECT is re-acknowledged as before. The grace's end (any path) stops it
  (`StationCore::onConnectionChanged` at DISCONNECTED; a flag only, safe from its own thread).
- **Only a proven PING ends a grace.** The idle receiver's single output is a PING whose payload absence
  is proven (`DecodeResult::ping_payload_absence_proven` = `payloadAbsenceProvenBeforeDecode`: a
  ratiometrically silent window, or a noise gap where the training says a payload would have shown).
  The peer's repeated DISCONNECT is the frame the grace waits for and may be the one on the air
  (INV-HALF-DUPLEX-REPLY-001); an idle decoder calls a wideband OFDM DISCONNECT anchor a PING below
  ~3 dB, where the LTS-pair test has no power (bench below: 8/8 at -3 dB, 6/8 at 0 dB), and none of
  those is proven.
- **The PING ends the grace, then goes the idle path.** `ModemEngine::onCloseGraceFrame` calls the PING
  gate StationCore installs (`Connection::endCloseGraceForPing`: the grace ends as its timeout would end
  it - "Remote disconnected" / "Mutual disconnect complete" - unless the station takes no calls; a closer
  without the peer's DISCONNECT is not in a grace and keeps waiting for its ACK), so the station is
  DISCONNECTED and its modem reset for idle; then `ModemEngine::notePingHeard` (the primary's PING path,
  factored out) sets the call's bandwidth from the PING's own chirp after the end reset it, and the PING
  callback answers it like any idle PING: PONG behind the front end's carrier sense. StationCore now takes
  the OFDM_NARROW override from `narrowbandCall()` (the chirp's bandwidth the modem has just set), not
  from the primary decoder, which the grace's end has reset to wideband (identical when the primary heard
  the PING). `transmitPong` tells every decoder a CONNECT may follow (`noteConnectMayFollow`): the primary
  did not call this PING, so it would otherwise take the CONNECT's first window for a PING
  (INV-HALF-DUPLEX-REPLY-001).
- **The first PING listens before it keys** (INV-PING-LBT-001). `Connection::connect` keys it only when
  `handshakeChannelBusy()` reads clear; otherwise the PROBING tick keys it once the channel clears
  (`first_ping_pending_`), held at most one PING timeout like a retry; the PING timeout runs from the PING
  keyed.
- GUI and TNC alike: all of it is StationCore's (guard in `UltraGuiOtaClient`).

**The grace's length** is derived from what it covers: `disconnectResponderGraceMs` = max(N R, T - R) + K
+ 30 ms over the closer's retry interval R, hard timeout T and useful retries N on the session's waveform
(same functions on both ends; the 5 s floor never binds). Wideband OFDM: R 8000, T 30000, N 2 -> 23 646 ms.
500 Hz: R 23 071 (the narrow ARQ's one-frame timeout, `turnRequestRetransmitMs`), T = 4R + K 93 557, N 3
-> 71 789 ms - exactly the closer's 500 Hz schedule, but that schedule is a DATA frame's, not the 1-CW
control exchange's (measured 5.7 s from queue to ACK), and K leaves out the 500 Hz anchor (1273 ms
against 2273 ms on the air). Not changed here: it is the closer's retry timing, and with a PING ending
the grace its length no longer delays a call. Filed as BUG-NARROW-CLOSE-TIMED-ON-DATA-RTO (P3).

**Tests.**
- New CTest `CloseGracePing` (`tests/test_close_grace_ping.cpp`): StationCore stations answer a wideband
  session then a wideband caller, a wideband session then a 500 Hz caller, a 500 Hz session then a
  wideband caller: the peer's DISCONNECT is acknowledged on the session's bandwidth and the idle receiver
  runs; after the proactive copies, a repeated DISCONNECT is re-acknowledged and the grace runs on; the
  PING ends the grace, stops the idle receiver and is answered with a PONG on the PING's bandwidth; the
  caller's CONNECT becomes a session on its bandwidth. Bench: the peer's DISCONNECT (wideband OFDM, 500 Hz
  OFDM, MC-DPSK; average in-band SNR over the burst, 8 trials each) at -3/0/+3/+6 dB never ends a grace
  (an idle station calls the wideband OFDM one a PING 8/8, 6/8, 1/8, 0/8); a PING at 10 dB always does.
  The proof's reach, informational: a PING ends a grace at +10/+3/0/-3 dB 8/6/0/0 of 8 wideband and
  8/8/2/0 of 8 at 500 Hz, where an idle station answers 8/8 at every one of them.
- `ConnectionAdaptive`: `test_ping_ends_close_grace` (wide OFDM, narrow OFDM, MC-DPSK; crossed close; a
  closer; not taking calls) and `test_first_ping_listens_before_keying` (held while busy, keyed on
  clear, timeout from the keyed PING, bounded by one PING timeout, idle channel keys at once).
- `UltraGuiOtaClient`: StationCore drives the gate and the receiver; neither front end does.
- Full `ctest`: 142/142 passed (the `TncScenario*` tests and `UltraTncSimAudio` included).

**TNC proof** (`tools/tnc_scenario.py --scenario reconnect,bw_switch --channel awgn --snr-db 10`, seeds
42 / 43 / 44, base 0c9c6184 against this change; seconds from the host's CONNECT to its CONNECTED):

| case | base | fix |
|---|---|---|
| reconnect connect1 (cold call) | 11.3 / 11.3 / 11.3 | 11.3 / 11.3 / 11.3 |
| reconnect connect2 (redial 3 s after the close) | 38.1 / 44.2 / 42.2 | **21.8 / 18.5 / 21.9** |
| bw_switch connect_500 (cold 500 Hz call) | 18.1 / 18.1 / 18.1 | 18.1 / 18.1 / 18.2 |
| bw_switch connect_wide (wideband call after the 500 Hz session) | 86.0 / 89.5 / 86.0 | **16.7 / 16.7 / 16.7** |

The other close / handshake scenarios on the same binary, seed 42, all PASS on both arms (base -> fix):
cancel (connect after the cancel 14.6 -> 14.5 s), abort (connect2 14.6 -> 14.6 s), noanswer (gives up
133.4 -> 134.4 s, connect after it 14.6 -> 14.7 s), simultaneous (34.2 -> 38.1 s: both first PINGs still
keyed 10 ms apart, the jittered retry decides), not_listening (BRAVO keyed nothing on either).

Seed 42 with the idle receiver alone (no first-PING listening): reconnect 40.8 s (the first PING lost
under the ACK copy, the retry 26 s later after the grace), bw_switch 38.5 s (the first PING lost the same
way, the retry answered in the grace). What is left of the redial: the first PING waits for the channel
to read clear - the ACK copy (energy, ~1 s) and then the decoder's chirp-lock evidence, held one CONNECT
airtime (~5 s) after the decode attempt on that copy (`rxSignalActiveWithin` stamps processing time, and
the failed attempt had already read the whole CONNECT span) - and, as on the base, the redial's CONNECT
goes as the 2-codeword fixed frame, not the FAST one (pre-existing, not investigated here). A process
that has just started reads the channel busy for ~0.3 s (the energy carrier sense is idle only after
`quiet_hold_ms` of heard quiet, `ChannelBusyDetector::idleForLocked`): its first PING waits that long
(TNC simultaneous: 0.1 -> 0.4 s).

**Replay corpus** (`tools/replay_corpus.sh`, base 0c9c6184 vs this change, 16 cases x 2 stations): IDENTICAL,
32 of 32 bundles decode to the same frame sequence. Expected: the replay drives a ModemEngine without
StationCore, so no close grace runs its idle receiver, and it keys nothing (no PONG); the decoders'
decisions are untouched (the new `ping_payload_absence_proven` only reports the verdict's evidence).

**Residual.** (1) Below ~+3 dB (wideband) / ~0 dB (500 Hz) on the bench a PING's payload absence is not
proven (its training is not informative), so such a caller still waits the grace, as before. (2) A closer
whose ACKs all faded is still deaf to PINGs until its ACK or hard timeout (30 s wideband, 93.6 s at
500 Hz): an anonymous PING does not tell it the peer heard the DISCONNECT. (3) A third station's PING
during a grace whose peer lacks every ACK copy ends the grace; that peer's close then ends on its hard
timeout. (4) The idle receiver is a third decoder thread for the grace (chirp searches only). GUI proof
pending.

---

## 2026-12-06: Dead state from the KNOWN_BUGS triage (four deletions, R13 closed with nothing to delete)

**What was wrong.** The 2026-12-06 triage found state that is written and never read, or built and never
applied. Each item was proven dead before deletion (every assignment, config path, settings/TNC parser,
virtual override and std::function binding grepped across src/ include/ tools/ tests/). No behaviour
changes: the replay corpus decodes identically.

**What changed.**
1. **`ConnectionConfig::connect_timeout_ms`** (`connection.hpp`): no reader anywhere; CONNECT retries run on
   `connectRetryIntervalMs`. No settings.ini key or TNC command parsed it (not an operator-facing setting);
   its only writers were two test lines (`test_protocol.cpp`), deleted with it.
2. **`ModemEngine::rx_filter_`**: built in `rebuildFilters()` and reset, never applied anywhere. Deleted (member,
   construction, reset); the log line says it configures the TX filter. The RX path has no band filter: the
   50-2950 Hz in-band SNR is a noise-referencing convention (`modemBandpassFirCoefficients`). `tx_filter_` stays.
3. **The SR-ARQ ACK repeat.** The repeat count was 1 on every path: MC-DPSK and 500 Hz set
   `kCarrierSenseAckRepeatCount` (= 1), wideband OFDM `kWideOFDMAckRepeatCount` (= 1), the member defaulted
   to 1, and no settings / TNC / env path reached `setAckRepeatCount` (only unit tests set 2). So the repeat
   queue never held a job in production. Deleted: the count and its setter/getter, `kCarrierSenseAckRepeatCount`,
   the job queue (`AckRepeatJob`, the `tick()` send loop, the scheduling and coalescing tail of `sendSack()`,
   `clearPendingAckRepeats()` and its call in `handleTurnover`, the four `.clear()` sites, the stats
   `ack_repeat_jobs_coalesced/_dropped`), the peer-burst guard, the policy helpers `ackRepeatDelayForCopy`,
   `ackRepeatDelayWithHalfDuplexGuard`, `ackRepeatTailGuardMs`, `ackRepeatJitterMs`, `kAckRepeatMaxJitterMs`,
   the ACK-copy parameter of `computeWideOFDMAckTimeoutMs` / `computeMCDPSKAckTimeoutMs` (copies x ack_ms
   -> ack_ms, identical at 1), the always-zero repeat tail of the data-turn ACK guard (now
   `dataTurnAckGuardMs()`, no argument) and the write-only `last_sack_base_`. Kept: the sender's duplicate-ACK
   window, which the repeat delay sized (`setAckRepeatDelay` -> `setAckDedupBasisMs`, same values: one control
   ACK's airtime + 60 ms on wideband, 80 ms default), and the DISCONNECT ACK's proactive repeats (a separate,
   live mechanism).
4. **The burst channel observation.** `Connection::setBurstChannelObservation` stored five values;
   `burst_obs_fading_`, `_coh_score_`, `_coh_valid_` and `_doppler_hz_` were never read, and
   `burst_obs_snr_db_` (the OFDM LTS reading + `kOfdmLegacyAnchorScaleOffsetDb` 8.70 dB) was read once, as
   `< 0` = "no observation this connection" in `updateRxAuthorityCommand`. A fed value is never < 0: the LTS
   estimator reports only when the debiased per-carrier S/N exceeds 1 (`signal_power > 2 x noise`,
   `channel_equalizer_lts.cpp`), so its in-band reading is > +0.26 dB wideband (59/1024) and > -7.24 dB at
   500 Hz (21/2048), and its EMA stays above that. The test was exactly "fed or not". Now
   `noteBurstChannelMeasured()` sets `burst_channel_measured_` (same call site, same condition,
   `modem.hasLastOFDMBroadbandSNR()`), and `kOfdmLegacyAnchorScaleOffsetDb` is deleted (no other user;
   comments that named it say so).

**R13 (REMOVAL_BACKLOG, DATA-turn grant debris): nothing to delete.** The grant-retransmit scaffolding
(`ULTRA_TURNOVER_REPEAT`) was already reverted by d6580c7e (2026-08-06). The reactive re-grant in
`handleTurnRequest` ("reasserting TURNOVER") is the only recovery of a lost TURNOVER on every waveform: the
light turn tokens (8772a16c) shorten the token (0.21 vs 1.41 s on wideband OFDM) but do not make it
unloseable, and without the branch the request would fall into the orphaned-turn grant, whose initiator
tie-break overturns a fair-budget yield by an initiator that still has data. KEEP; REMOVAL_BACKLOG R13 has
the evidence and the run that would measure how often it fires (the replay corpus has no turn exchange).

**Tests.** Deleted with the repeat: five SR-ARQ unit tests that set a count of 2
(`test_cumulative_ack_repeats_when_enabled`, `..._waits_past_peer_burst_guard`, `..._peer_guard_can_be_zero_...`,
`test_hole_sack_repeat_stays_prompt`, `..._coalesces_superseded_state`), `test_ack_repeat_policy`, the
`ackRepeatTailGuardMs` and `kCarrierSenseAckRepeatCount == 1` checks, and CTest `MCDPSKAckTurnaround` (its one
assertion was the count). Kept on the production API: `test_remote_mode_change_ack_is_single_by_default`
(one MODE_CHANGE ACK, nothing more over a 2 s drain); the window=4 wide ACK timeout pin moves 9446 -> 9230 ms
(it was pinned with two ACK copies; one 216 ms DQPSK R1/2 ACK less). Callers of `computeWideOFDMAckTimeoutMs`
dropped the count argument; none was left passing it into the `cw_count` slot.

**Verification.**
- Full build (Release); `ctest --test-dir build -j3 -E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`: 131/131 pass.
- Replay corpus, base 4388e0b5 vs this change (`tools/replay_corpus.sh`, 16 cases x 2 stations): IDENTICAL, 32 of 32 bundles decode to the same frame sequence.

## 2026-12-06: the tone ACK's era echo is under the CRC; a file cancel keeps the era (BUG-TONEACK-EPOCH-UNPROTECTED) - WIRE CHANGE

**WIRE CHANGE (minimal).** A tone ACK whose move-epoch echo is 1, 2 or 3 now carries a different CRC
field; an epoch-0 ACK is bit-identical to before. A station on an earlier build rejects (CRC failure =
ACK lost) every ACK of ours that echoes era 1-3, and we reject its; until a session's first move-epoch
bump (a rate change or abort with frames in flight, a file cancel) the two still interoperate. No bit
moved, no airtime changed.

**What was broken.** (1) The tone-ACK payload's CRC-12 covered bits 0-25, the drive advisory and the
rung command, not the move-epoch echo (bits 40-41). The (15,11) Hamming code corrects one bit per block;
two bit errors in block 3 mis-correct, and one that rewrote the echo onto the sender's CURRENT era passed
the CRC and the era gate: a stale-era ACK then retired seqs of the new era (the phantom-retire the epoch
exists to stop). (2) `SelectiveRepeatARQ::reset()` zeroes `tx_epoch_`, and
`Connection::clearFileTransferArqState()` called it mid-connection on every file cancel (local or the
peer's FILE_CANCEL): sequence numbers restart at 0 for other content, in era 0 again, so a late ACK of
the cancelled transfer that echoed 0 passed the gate and could retire the next transfer's seq 0.

**What changed.**
- `tone_burst_payload.cpp`: `payloadCrc` = CRC-12 of the span's message (unchanged) XOR the zero-init
  CRC register of e(x) x^span, e the 2-bit epoch - the CRC of the message with the epoch appended as its
  two highest bits, up to a constant chosen so the epoch's term vanishes at 0. CRC linearity: it detects
  every error pattern the widened CRC does, and any changed epoch changes the field (e(x) x^span is
  nonzero modulo the generator: x is invertible mod 0x80F, e has degree < 12). Both spans (the 28-bit
  test span and the 30-bit production span) cover it. `crc12()` itself is unchanged.
- `SelectiveRepeatARQ::resetForNewTransfer()`: the window restarts at seq 0 as `reset()` does, the TX
  era is bumped if this era put any seq on the air (the restart re-uses them; the first frame after it
  carries EPOCH_REBASE at seq 0, so the peer re-anchors whether or not it reset too), the RX era stays the
  peer's (its re-numbered frames carry its new era). `Connection::clearFileTransferArqState` uses it;
  `reset()` (both eras to 0) stays at session boundaries only (enterConnected, enterDisconnected,
  Connection::reset).
- Comments in `tone_burst_constants.hpp` / `tone_burst_payload.hpp`; KNOWN_BUGS; MODEM_INFRASTRUCTURE_MAP
  (the move-epoch residuals).

**Test.** `ToneBurstAckPayload`: new `test_move_epoch_is_crc_covered` (in both spans and every era, any
other era under the same CRC field is rejected; the dibit codec round-trips the echo; an epoch-0 ACK's
CRC field equals `crc12` of the 30-bit message, the pre-coverage wire; era 1 changes only the CRC field
and the epoch bits) and the existing span test now expects a flipped epoch bit to fail - failed before.
`ConnectionAdaptive` `test_file_cancel_keeps_the_move_epoch`: era 1, a file's first group on the air,
`cancelFileTransfer()` -> era 2 (failed before: era 0); the next DATA at seq 0 carries era 2; late ACKs
echoing era 1 or 0 are ignored and do not retire it; the era-2 ACK does. `Protocol`'s two file-cancel
cases (receiver and sender cancel, two engines end to end) pass. **GUI proof pending.**

**Replay corpus** (`tools/replay_corpus.sh`, base 4388e0b5 vs the four 2026-12-06 fixes): 29 of 32 bundles
decode identically. The three that differ are senders' tone-ACK detections only (the corpus was recorded
by builds with the old CRC): every recorded ACK echoing era 1 or 2 now fails its CRC (wb_awgn3/alpha: the
3 ACKs after its era-1 switch; wb_good5_s44_misses/alpha: the 10 of eras 1-2), every era-0 ACK decodes
as before; and in mc_awgn-5/alpha and wb_good5_s44_misses/alpha one noise candidate - a NACK with a
non-zero mask, era 1 / 2, 3 Hamming-corrected blocks - passes the new CRC where the old one failed it
(a different set of the same 2^-12 per-candidate false passes; in mc_awgn-5 it pre-empts the true era-0
ACK of group 11). The replay runs without the sender's acceptance predicate; a live sender rejects
both (`isToneBurstAckCandidatePlausible`: a NACK other than the WAITING-REBASE voice, a wrong era) and
keeps listening. Re-record the corpus (`--record`) for ACK fidelity after an era change.

---

## 2026-12-06: the half-open CONNECT fallback reads 16-FSK retries; one CONNECT_ACK replay per transmission (BUG-HALF-OPEN-FALLBACK-STALE-MFSK)

**What was broken.** A responder that sent CONNECT_ACK and switched its primary decoder to OFDM_CHIRP
(half-open: no frame from the initiator yet) keeps a fallback for the initiator's repeated CONNECT
(`tryDecodePendingHandshakeMCDPSKConnect`). It demodulated the span on a local MC-DPSK waveform, but the
16-FSK attempt (`decodeHandshakeMfskFrame`) read `waveform_`, which in this OFDM decoder is never an
MC-DPSK waveform, so it returned at once: the fallback read DBPSK only. Every wideband CONNECT retry -
everything a half-open responder hears again - is the 16-FSK handshake frame. Measured by the new
decoder-level case on the unfixed code: the fallback delivers 0 CONNECTs from a 16-FSK retry.

**What changed.**
- `decodeMCDPSKFrame` / `decodeMCDPSKFrameImpl` / `decodeFixedConnectFrame` / `decodeHandshakeMfskFrame`
  take the waveform that demodulated the soft bits (`waveform_` when none is given, unchanged for every
  other caller); the 16-FSK attempt re-reads that waveform's last frame at that waveform's profile
  (`handshake_mfsk::fits`). The fallback passes its own `MCDPSKWaveform` and places the span on the
  lifetime clock (`current_frame_stream_pos_`) for the copy combining (INV-HANDSHAKE-COMBINE-001); the
  decoded modulation it records is the fallback's (DBPSK), no longer the OFDM waveform's.
- Measured before changing it: on a half-open wideband ModemEngine the MC-DPSK dual-listen listener
  already decodes a 16-FSK retry (CTest `DualListenEngine`: 1 delivery before the fix, 2 after), and every
  delivered duplicate CONNECT replayed the cached CONNECT_ACK - so two decoders reading one transmission
  would have keyed two CONNECT_ACKs back to back, the second while the initiator starts its first frame
  (a DBPSK CONNECT heard by both already did). `Connection::handleConnect` now replays once per peer
  CONNECT transmission: a duplicate within half a CONNECT retry interval (`connectRetryIntervalMs() / 2`,
  the same formula the initiator's retry timer uses, on the session clock `connected_time_ms_`) of the
  last replay is the transmission already answered. Distinct retries are at least one interval apart;
  the two decoders' latencies differ by seconds.
- INV-HANDSHAKE-HALFOPEN-001 (INVARIANTS.md).

**Test.** `StreamingMCDPSK`: the half-open fallback case now runs for a DBPSK CONNECT and for a 16-FSK
retry (delivered once, flagged 16-FSK, measurement-clean, a repeated copy delivered again; failed before).
`ConnectionAdaptive` `test_duplicate_connect_replays_once_per_peer_transmission`: a copy 1.5 s later is
not replayed, the next retry half an interval later is (failed before: two replays). `DualListenEngine`:
a half-open ModemEngine hears a 16-FSK retry (as 16-FSK). **GUI proof pending:** a half-open responder
whose initiator retries on 16-FSK (fading low-SNR connect): one "re-sending cached CONNECT_ACK" per retry.

---

## 2026-12-06: setOFDMConfig parks the waveform it replaces (BUG-CHIRP-SEARCH-SEGV residual)

**What was broken.** `StreamingDecoder::setOFDMConfig` runs on the protocol / GUI thread
(`ModemEngine::setWaveformMode` / `setDataMode`) and assigned `waveform_` inline, destroying the object
the decode thread may be inside: its search calls the waveform through a raw pointer without the ring
mutex, which guards the ring, not the pointer. The use-after-free `setMode` was fixed for in 79fe2874
(BUG-DISCONNECT-WAVEFORM-SWAP-SIGSEGV), left in the one other off-thread swap. Reachable only on a
non-connected OFDM decoder (it returns early in MC-DPSK mode, and a connected one is reconfigured through
the deferred `setConnectedOFDMMode`), so no crash is attributed to it; found in the 2026-12-06 triage.

**What changed.** `setOFDMConfig` builds and configures the new waveform (carrier mask included) before
publishing it, and moves the replaced one into `retired_waveforms_`, which the decode thread frees at the
top of its next `processBuffer` where no waveform call is in flight - setMode's pattern. Swap semantics
are unchanged; only the free is postponed. Not a TSan-clean design (the `unique_ptr` itself is still
written under the ring mutex and read without it, as in `setMode`); what it removes is the destruction
under a running search.

**Test.** CTest `StreamingConfig`, new `test_ofdm_config_retires_the_replaced_waveform`: on a
non-connected OFDM decoder, `setOFDMConfig` rebuilds the waveform, the replaced one is parked (count +1;
failed before the fix) and still a live object; then a decode thread runs its search on fed audio while
the main thread calls `setOFDMConfig` 150 times (a smoke test in Release, the use-after-free check under
the CI's ASan build). StreamingConfig 150/150.

---

## 2026-12-06: the bandwidth a station answers on is the call's (BUG-STICKY-NARROWBAND-DETECTION)

**What was broken.** One genuine 500 Hz caller made a station narrowband for every later caller until
restart. Three latches, none undone: the decoder's detected bandwidth went NARROW on a narrowband lock and
the only way back to WIDE was guarded by `!= NARROW` (`streaming_sync_acquisition.cpp`), and neither
`reset()` nor a disconnect cleared it; each later PING then re-armed the encoder's narrowband control frames
(`modem_dual_listen.cpp`; the TNC's `on_ping_heard` set the operator's flag) and StationCore's OFDM_NARROW
override; and the idle decoder kept the narrowband MC-DPSK waveform it switched to, whose search finds no
wideband chirp - deaf to every wideband caller (the state BUG-FALSE-NARROWBAND-LOCK found after a false
lock). Measured by the new CTest on the unfixed code: after a 500 Hz PING a wideband PING is not heard at
all; after a 500 Hz session it is heard, read as narrowband and answered with a narrowband PONG and
CONNECT_ACK, and the StationCore station negotiates OFDM_NARROW with a wideband caller.

**What changed.** The bandwidth is a property of the CALL, decided by the chirp heard and ended with the
call, in the code every front end shares:
- `StreamingDecoder`: each accepted lock sets the bandwidth it was on, both ways (the lock's detector, or
  the decoder's own waveform: OFDM_NARROW or the 500 Hz MC-DPSK profile). An idle decoder's dual-listen
  searches the OTHER bandwidth: the 500 Hz chirp while its waveform is wideband (as before), the wideband
  chirp while a 500 Hz call has it on the narrowband profile (`tryWidebandDualListenSync`, the same
  detector and acceptance as the wideband waveform's own search; a lock switches the waveform back).
  `endCallBandwidth` (any thread; also on `reset(true)` and a session's end in `setMode`, never on the
  turnaround's echo-clear `reset(false)`, which runs between a narrowband PING's PONG and its CONNECT):
  detection WIDE, the idle waveform back to wideband, the replaced one parked for the decode thread.
  `detected_bandwidth_` is atomic (written by the decode thread and a session's end).
- `ModemEngine`: control frames are narrowband when the OPERATOR asks (`setNarrowbandControl`, unchanged
  callers: the GUI's 500 Hz selection and forced waveform, the TNC's BW500, the CLI) OR the CALL is
  narrowband. The call's bandwidth is set by each PING / PONG heard and by each handshake frame delivered
  while not connected (before the reply is built), cleared by `endCall()` (StationCore at every
  DISCONNECTED, `setConnected(false)`, `reset()`) and by our own PING (a call of our own is on the
  operator's bandwidth).
- `StationCore`: the protocol's OFDM_NARROW override follows each PING / PONG, both ways, while idle or
  probing (a stray PING during a handshake does not re-price it).
- `ultra_tnc`: `on_ping_heard` no longer calls `setNarrowbandControl(true)` (that set the operator's
  bandwidth for good).
INV-CALL-BANDWIDTH-001 (INVARIANTS.md). Receive side level-free: the added search is the same normalized
chirp correlation; the CTest runs at receive gains -40, 0 and +10 dB.

**Test.** New CTest `CallBandwidth` (`tests/test_call_bandwidth.cpp`): ModemEngine alone - a 500 Hz PING,
a wideband PING, a 500 Hz PING again, each answered on its own band (at -40/0/+10 dB receive gain); a 500 Hz
session, its end, then a wideband caller's PING and CONNECT answered wideband; and a StationCore station
(ModemEngine + ProtocolEngine) that answers a 500 Hz call (OFDM_NARROW session), is aborted, then answers a
wideband caller wideband with a non-narrow session. The answers' band is measured on the audio (share of
energy in 1100-1900 Hz) and by a fresh station's decoder. On the unfixed code 11 of the 22 checks of its first, single-gain version failed (every wideband check
after a 500 Hz call); all 38 checks of the final version (three receive gains) pass.
Targeted CTests (DualListenEngine, StreamingMCDPSK, EngineConcurrency, FastHandshake, PingGapSpectral,
TxBurstHardwareNormalization, Replay, StreamingConfig, CliLoopback) pass. **GUI / TNC proof pending:** a
500 Hz session then a wideband session against one long-running station.

---

## 2026-12-06: KNOWN_BUGS triage

**What was wrong.** `docs/KNOWN_BUGS.md` "Active Issues" held 151 items (top-level entries, the 2026-11-23
TNC list's items and two stray `##` sections after Fixed Bugs). About a third were already fixed or closed
but never moved, and many open ones named deleted knobs (`ULTRA_FAST`, `ULTRA_NARROW_RATE_ADAPT`,
`ULTRA_LIGHT_TURN_TOKENS`, ...), deleted code paths or line numbers months old.

**What changed (docs only, no code).** Every item was checked against the code at 1b899659 (file:line,
`git log -S` for deletions, the CHANGELOG):
- **FIXED: 79**, moved to the top of Fixed Bugs with the evidence. 51 of them were already marked
  fixed or closed and only misfiled (each fix re-checked in the code). The 28 newly closed include
  BUG-NARROW-NO-ADAPT (climb-only 500 Hz adaptation since 2026-12-03), BUG-TURNOVER-GRANT-LOST-IN-REQUESTER-ECHO
  (light turn tokens unconditional, 8772a16c), BUG-HANDSHAKE-DBPSK-AT-HIGH-SNR (fast first CONNECT,
  619753b9), BUG-IDLE-PING-FROM-OFDM-CHIRP (31fa085f; CTest `PingGapSpectral` sends that exact case),
  BUG-CHIRP-SEARCH-SEGV (its two crash reports were root-caused the same day as
  BUG-MCDPSK-CONFIG-SWAP-SIGSEGV, 92ad9435), BUG-TEARDOWN-001 (79fe2874), BUG-HARNESS-BURST-CHUNK-STALE
  and BUG-MODERATE-8PSK-COHERENT-FLOOR (both re-measured, below), and the 500 Hz singleton / climb-tail fixes
  whose GUI re-checks had in fact run (docs/NARROWBAND_500HZ_2026_12_02.md).
- **OBSOLETE: 13**, moved to Fixed Bugs: the code or knob they describe was deleted or replaced -
  BUG-CONNECT-PICK-LOW-SNR-FADING (its Good 8 dB floor is gone; the 2026-12-02 crossover campaign set the
  floors on the selection SNR itself), BUG-FADING-INDEX-BLIND (CV index replaced, 12996a09),
  BUG-LADDER-SNR-DB-MEAN (the dB ring went with the legacy ladder, R14), BUG-CONNECT-SNR-VARIANCE,
  BUG-ANCHOR-WAIT-NO-ACK-STALL, BUG-QAM16-RIG-ANCHOR-COLLAPSE, BUG-IONOS-PI5-CHEAP-DAC, BUG-CTRL-001,
  BUG-CFO-001, BUG-8PSK-001, BUG-EVM-FULL-CHASES-WINDOW, EXPERIMENT-PSDR-ACQUISITION-DIVERSITY,
  BUG-FIRST-OFDM-FRAME-LTS-CFO.
- **STILL OPEN: 49**, each with an "UPDATE 2026-12-06" line (current state, corrected file:line and knob
  facts, next step). One was re-scoped into its own entry: BUG-STICKY-NARROWBAND-DETECTION (P2) - the
  decoder's narrowband detection never returns to wideband (`streaming_sync_acquisition.cpp:931`), so
  after one 500 Hz caller every later PING re-arms narrowband control and the OFDM_NARROW override
  (code reading, not yet measured). BUG-HALF-OPEN-FALLBACK-STALE-MFSK was restated: the M-FSK attempt
  never runs there (it does not read a stale frame), so the fallback misses 16-FSK CONNECT retries.
- **NEEDS MEASUREMENT: 10**, kept open with the exact `tools/gui_qso_scenario.sh` cases in each entry and
  listed at the top of Active Issues (plus three rig-only items).
- Priorities re-rated on the evidence: BUG-COHERENCE-THRESHOLD-PLATFORM-BROKEN P1 -> P2 (the rung
  symptom is gone; the pin still feeds the follow floor, CW count and label);
  BUG-HOP-DESCRIPTOR-DROPS-WARM-TIMING P1 -> P2; BUG-LATENT-CLASS-SPACING, BUG-LISTENER-DATA-AIDED-OVERREAD,
  BUG-RIG-LOW-CARRIERS-OUTSIDE-SSB-FILTER, BUG-GUI-RX-CONSUMER-STALL-OVERRUN, BUG-GUI-GATE-EARLY-EXIT-FLAKE
  and the interactive turn cost P2 -> P3; BUG-MEASURE-ACK-FER-SESSION-CONFIGS, BUG-ESCAPE-MODECHANGE-ON-HEARD-LINK
  and BUG-FOLLOW-STAYS-MCDPSK-ON-GOOD-10DB to P4; the sticky narrowband receiver P3 -> P2. No P1 remains.
- `docs/MODEM_INFRASTRUCTURE_MAP.md`: the OFDM_NARROW paragraph no longer calls BUG-NARROW-NO-ADAPT open;
  the stale-doc note on BUG-BURST-STALE-GEOMETRY / BUG-BURST-HEADNULL-DROP and the move-epoch residuals
  name the entries' new state.

**Measured for the triage** (this build, `measure_ack_fer`, niced): `--config burst_chunk --seed 7
--group 8 --n 4` recovers 32/32 frames at AWGN 25 dB QPSK R1/2 (BUG-HARNESS-BURST-CHUNK-STALE: was 0/32)
and at AWGN 20 dB 8PSK R2/3 and 16QAM R2/3 (BUG-HARNESS-002 defect 2); ITU Moderate 8PSK R2/3 burst
frames (`--n 16`, seeds 1-3) 365/384 at 20 dB (FER 4.9 %) and 384/384 at 26 dB, against the 30.6 % /
15.3 % BUG-MODERATE-8PSK-COHERENT-FLOOR recorded on LDPC frames. CTests ConnectionPolicy, WaveformFollow,
LatentRateController, EvmRateSelector, PingDetector, PingGapSpectral, StreamingFramePolicy, FastHandshake
and BurstStaleGeometry pass on this build.

## 2026-12-05: GUI race for the PING-verdict fixes (now 5095400d + 31fa085f)

GUI gate, --cfo-hz 7.3, 1 KB, 8d15059f vs the fixes:
- **80m QRN bed, 3 dB:** every seed connects at the first PING (12-15 s). Main took 40-46 s on seeds 44 and 45 (totals 94 -> 45 s and 77 -> 47 s).
- **Receive gain -40 / +10 dB:** connect 38-40 -> 14.6 s.
- **500 Hz:** QRN 6 dB connect 42 -> 18 s; power line 6 dB 46 -> 18 s (92 -> 65 s); QRN 10 dB 91 -> 68 s.
- **Identical:** wideband power line, AWGN 0 / -10, QRN -6 dB, 500 Hz AWGN 6 / 10.

BUG-PING-CLASSIFIER-CRASH, BUG-PING-OFDM-ANCHOR and BUG-NB-CHIRP-FALSE-LOCK-NONSTATIONARY moved to Fixed.

## 2026-12-05: GUI race for the lost-descriptor rung fix (now 520c634d)

GUI gate, --cfo-hz 7.3, 8d15059f vs the fix:
- **ITU Good 20 s42**, the case that made main reproducibly slower than v0.6.4.5: 95 -> 56 s, retransmission timeouts 8 -> 0.
- **Also faster:** Good 5 s44 108 -> 90 s, Poor 15 s44 58 -> 44 s, 500 Hz Good 10 155 -> 136 s, the AWGN dip 92 -> 77 s.
- **Identical:** the 15 other cases.

Details: KNOWN_BUGS BUG-DESC-LOST-MEMBERS-AT-OLD-RUNG (Fixed).

## 2026-12-05: a frame whose burst descriptor was lost is tried at the rung its receiver commanded (BUG-DESC-LOST-MEMBERS-AT-OLD-RUNG, INV-DESC-RUNG-PRIOR-001)

**Broken:** GUI gate ITU Good 20 dB seed 42 (`--cfo-hz 7.3`, 8 KB) took 95 s with 8 RTOs on every run of
main (the last release: 62-65 s). BRAVO commanded QPSK R2/3 -> 8PSK R2/3 in its tone ACK; ALPHA obeyed
and sent 8 frames behind a descriptor BRAVO missed. BRAVO acquired the next 7 frames by their structure
and demodulated each at QPSK R2/3 cw8, the OLD rung (EVM 5.6-6.4 dB on a ~15 dB channel): nothing
delivered, RTO at 59 s; the resend's descriptor fell into BRAVO's own ACK and its marker-only group was
armed at the old rung too. Recorded as replay corpus case `wb_good20_s42_desc_lost_switch`.

**Root cause:** a connected OFDM frame outside a descriptor's group was demodulated only at the
decoder's data mode, the last rung in use (`escalateConnectedOfdmPeek` / `decodeFrame` /
`armBurstAccumulation` read `code_rate_` and `fixed_frame_codewords_`), though the receiver had decided
the new rung itself (`Connection::updateRxAuthorityCommand`). Nothing carried the command to the
decoder. Members of a switch that changes the pilot grid (QPSK R1/4 <-> R1/2, 64QAM R2/3 <-> R3/4)
were not even acquired: the structure search's templates were the control grid and the grid in use.

**Changed (principle: without a descriptor, the receiver's best prior for the burst's rung is what it
commanded; the rung in use is the alternative; the CRC judges; at most one extra demodulation per frame,
none once a frame decoded):**
- `Connection::publishRxRungPrior` (`connection_rate.cpp`, called from the tone-ACK emit callback): every
  ACK keyed in an OFDM session hands the modem the rung its command word names and the codeword count
  the sender's rule gives it on this channel (`channelFrameCodewordsFor`, now also what
  `tryDescriptorModeSwitch` commits); none when the ACK commands no OFDM rung. Wired once for GUI and TNC
  in `wireModemToProtocol` -> `ModemEngine::setRxRungPrior` (logs `RX rung prior: ...`) -> every
  decoder's `setCommandedRungPrior`.
- `StreamingDecoder` (`streaming_ofdm_decode.cpp`, "DESCRIPTORLESS RUNG HYPOTHESES"): after the
  control-first peek of a connected OFDM frame outside any descriptor's group, when the prior names
  another rung than the one in use and no decode settled it since that ACK, `beginRungTrial` switches
  the decode profile to the commanded rung (its grid, codeword count and frame span; the readiness
  check and slice cover both rungs' frames, `rungTrialSpanSamples`, `dataFrameCodewords`). A CRC
  failure, or LLRs that read as no frame, moves the frame ONCE to the rung in use
  (`fallBackFromRungTrial`: re-sliced from the ring, a marked head's LTS1 restored). A DATA frame
  decoded at the commanded rung adopts it (`adoptCommandedRung`: profile and codeword count kept, the
  DESC-SWITCH callback before the frame is delivered); at the rung in use, or a consumed descriptor,
  sets the prior aside until the next ACK (`settleRungPrior`). A lone frame decoded at a lower rate of a
  constellation both rungs share proves neither (`last_decoded_data_rate_`).
- A marked group head without its descriptor is decoded first while the rung is in doubt; the
  marker-only group is armed only at the rung its CRC proved (decoded at neither: no group, its
  members are acquired one by one).
- The adoption's protocol follow-through (`setDataMode` -> `setConnectedOFDMMode` for the same waveform,
  grid and rung) keeps the decoder's state (`rung_adopted_pending_` in
  `applyPendingConnectedOFDMMode`): no rebuild, no jump of the search cursor past the next member.
- A first demodulation on another pilot grid than the rung in use feeds its pilot CFO back only after
  its CRC passed (a demodulation measures CFO only on the pilots the frame carries).
- `OFDMChirpWaveform::detectFrameStructure`: while the commanded rung is in doubt its grid is a third
  template (`setStructurePriorPilotSpacing`, counted in the union bound; no prior: the template set and
  threshold as before). Without it the CTest's QPSK R1/2 members were never acquired by a QPSK R1/4
  receiver.
- Replay: `appendRxRungPriorActionsFromGuiLog` (`event_timeline.cpp`) reads the station's priors from
  the bundle's GUI log - the `RX rung prior:` lines, or, in an older log, each ACK's command rebuilt
  from the verdict logged with it (`LATENT-RATE idx A -> B`, `RX-AUTHORITY FINAL hold idx H`) and its
  low three bits (`ToneBurstAck encoded ... rate_hint=R`) - and `replay_runner.cpp` applies them
  (`StationAction::RxRungPrior`; an old-format prior gets the rung's frame layout, `recommendCWCount`).
- `measure_ack_fer --config burst_chunk`: `--rx-mod/--rx-rate/--rx-cw` (the receiver's rung in use)
  and `--rx-prior 1` (it holds the sender's rung as commanded); stderr `# rung_prior trials= fallbacks=
  adoptions=`.
- CTest `DescriptorlessRungPrior` (`tests/test_descriptorless_rung_prior.cpp`).

**Verification:**
- Replay corpus, base 8d15059f vs fix: 31 of 32 bundles identical. `wb_good20_s42_desc_lost_switch/bravo`:
  the first transmission delivers seq 11-17 (7 of 8; the head died with the descriptor) at 39-47 s,
  adopting 8PSK R2/3 on the first decoded member; the RTO resend's marker group (seq 10-13) is delivered
  at 67 s. Base: nothing until 83 s. Other bundles: priors in every OFDM receiver; trials only in
  `wb_good5_s44_misses/bravo` (3 frames while QPSK R1/2 was commanded, failed at both rungs, as at base).
- `measure_ack_fer burst_chunk`, 6 bursts of 8 (2 at 500 Hz), receiver at another rung, without / with
  the prior (same-rung baseline): Good 20 8PSK R2/3 over QPSK R2/3, light head 0 / 48 (48), full-anchor
  marked head 0 / 48 (48); Good 10 QPSK R1/2 over R1/4 (grid change) 0 / 46 (46; without the prior all
  6 chunks never synced); 500 Hz AWGN 20 8PSK R2/3 over QPSK R1/2 0 / 12 (12). Every trial adopted, no
  fallback.
- CTest: 131/131 (TncScenario, OtasimServeSmoke, UltraGuiOtaClient, UltraTncSimAudio excluded),
  DescriptorlessRungPrior among them; with its third structure template removed, the grid-change case
  fails (0/4 members acquired).

## 2026-12-05: GUI race for the fading-index fix (now 12996a09)

GUI gate, --cfo-hz 7.3, main vs fix:
- **ITU Good 5:** 486 -> 416 s over 5 seeds.
- **500 Hz Good 10:** 432 -> 386 s over 3 seeds.
- **AWGN 3:** 255 -> 248 s.
- **ITU Poor 15:** 368 -> 394 s over 9 seeds, within spread (6 of 9 within +-3 s).
- **Identical:** Moderate 15 / 20, Good 10 / 20, AWGN 8 / 20, 500 Hz AWGN 20 and the dip.

Details: KNOWN_BUGS BUG-OFDM-FADING-INDEX-READS-AWGN-AS-GOOD (Fixed).

## 2026-12-05: delete the uncalled waveform-interface methods and six Connection accessors

A call-site count over the waveform interface found methods that every waveform implemented and nothing called:
- `IWaveform::getMode`, `getStatusString`, `getThroughput` and `getMinSamplesForSearch`, with the two waveforms' implementations.
- Six `WaveformCapabilities` fields written and never read: `supports_cfo_correction`, `supports_doppler_correction`, `supports_differential`, `min_snr_db`, `max_snr_db` and `max_throughput_bps`. One wideband value was still annotated "lower than Schmidl-Cox".
- Kept: `requires_pilots` and `preamble_duration_ms`, which are read.

The same count over Connection found six accessors with no caller: `getCoherenceScore`, `getCoherenceDopplerHz`, `coherenceValid`, `getSoftCombiningHARQ`, `halfDuplexInteractive` and `isHandshakeConfirmed`. Their members stay; other code reads them.

**Verification:** replay corpus identical (30/30); ctest 129/129; a clean build of everything, tests included.

## 2026-12-05: delete MC-DPSK's internal chirp search (never ran)

Every production caller primes `MultiCarrierDPSKDemodulator` with the chirp it found (`MCDPSKWaveform::process` -> `setChirpDetected`), so the demodulator's own chirp search never ran: `processIdle`, which was reached only from the IDLE state. Neither did anything it fed.

**Deleted:**
- `external_chirp_detected_` and the chirp offset it switched.
- The internal path's CFO "sanity check". It took a dual-chirp CFO under 0.1 Hz to mean "no chirp reading", the 0 Hz-sentinel pattern BUG-PEER-CFO-ZERO-SENTINEL warns against.
- An absolute `rms > 0.05` payload gate (INV-RX-LEVEL-001).
- `chirp_position_`, `chirp_samples_` and `preamble_samples_`, which were only ever written.
- The demodulator's `chirp_sync_` member.
- `MultiCarrierDPSKConfig::chirp_threshold`.

An unprimed demodulator now returns at once.

**Verification:** replay corpus identical on all 30 bundles; ctest 129/129.

## 2026-12-05: remove unused #include lines (include hygiene, no behaviour change)

**What.** 246 `#include` lines removed in 99 files (src/, include/, tools/, tests/). 30 direct includes
added in 25 files where a removal took away something the file used only transitively (include what
you use): e.g. `diagnostics/redaction.hpp` in the six files that call the redaction helpers, which
`diagnostics_recorder.hpp` no longer drags in; `fec/codec_interface.hpp` in place of `ultra/fec.hpp` +
`fec/codec_factory.hpp` in `frame_decoder.hpp`; `gui/modem/modem_types.hpp` in place of the whole
`modem_engine.hpp` in `widgets/controls.hpp`. `ofdm/demodulator_constants.hpp` gains `<cstdint>` (it
used `uint32_t` without it and did not compile on its own). The umbrella headers
`protocol/connection_policy.hpp` and `psk/multi_carrier_dpsk.hpp` mark their includes
`// IWYU pragma: export`, so the tools (and the editor's clangd) count a use of any part as a use of
the umbrella. No code line changed.

**How found.** `clang-include-cleaner` (LLVM 22) on every compile entry (each target's defines) and
every header, once with the Release flags and once with NDEBUG undefined; a removal needed both.
Kept on purpose: includes used only in a `_WIN32` branch (checked with `unifdef`: `<atomic>`
main_gui.cpp, `<algorithm>` serial_ptt.cpp, `<algorithm>`/`<limits>` socket_compat.cpp, `<fstream>`
diagnostics_recorder.hpp), `tests/env_compat.hpp` (the MSVC setenv shim), every POSIX/SDL header
(include-cleaner attributes their symbols to private platform headers), and headers whose namespace
a `using namespace` / namespace alias names (`demodulator_constants.hpp`, `streaming_decode_policy.hpp`,
`sync/signal_policy.hpp`).

**Verification.**
- Full build: the same 30 warnings as 3b35158c (thirdparty stb + linker only).
- ctest (`-E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`): 129/129 pass.
- Portability: every compile entry syntax-checked with libc++'s `_LIBCPP_REMOVE_TRANSITIVE_INCLUDES`
  (std headers stop leaking each other, the local stand-in for libstdc++ / MSVC STL): 635/635 pass,
  before and after.
- Object code: 590 of 650 object files byte-identical to 3b35158c's. The other 60 differ only in
  assert/`__LINE__` line numbers, the build-info dirty stamp, and static initializers for the
  `logging.hpp` / `phy_diagnostics.hpp` inline variables that a translation unit no longer emits once
  it stops including the header (the variables are still initialized by the units that use them).
- Replay corpus: IDENTICAL on all 32 bundles.
- Clean build, `-j3`, back to back on a shared machine (load ~9): 192.7 -> 187.0 s wall, 571 -> 554
  CPU-s (-3 %, about the run-to-run spread). The load-independent measure: preprocessed source over
  the 635 compile entries 46.5 M -> 45.0 M lines (-3.4 %); the largest cuts are `widgets/controls.cpp`
  (-20 %, no longer pulls in `modem_engine.hpp`) and `streaming_mcdpsk_decode.cpp` (-9.5 %).

## 2026-12-05: GUI race for the certified-CFO step fix (e44be0f0)

GUI gate, --cfo-hz 7.3, 2 KB unless noted, 973163c7 (main) vs e44be0f0.
- **500 Hz with a CFO step at 40 s:** every case was FAIL at ~405 s with 14-20 retransmission timeouts; each is now PASS at 78-103 s with none.
  - +4 Hz: AWGN 10 on seeds 42/43/44, Good 10 on 42/43, Moderate 20 (105 -> 78 s).
  - -4 Hz: AWGN 10.
  - +6 Hz: AWGN 20.
  - A +2 Hz step was already followed (78 / 78 s).
- **Wideband steps** were already followed: AWGN 20 at +2 / +6 Hz (8 KB) is 47 / 47 s. Good 15 +4 Hz (4 KB): 75 -> 57 s, 44 -> 44 s.
- **No-step controls** are identical or within fading spread, and no re-decode fired on any of them. Wideband Poor 15 came in at 44/47 vs 51/40 s.

## 2026-12-05: the OFDM fading index needs no noise model and leaves out the link's static response (BUG-OFDM-FADING-INDEX-READS-AWGN-AS-GOOD)

**What broke.** The OFDM LTS fading index (across-carrier CV of |H|, less 0.25 / (SNR M) with the
IN-BAND SNR) called a channel that does not fade "Good": through the production receiver it read
AWGN 0 / 3 / 5 dB at a median 0.23 / 0.19 / 0.16 against the 0.15 boundary (81 / 72 / 67 % of the
frames "fading"), and it carried the link's static response: 0.05 at 30 dB on the plain gate path (the
peak-control clip distortion of the LTS: a power-variance statistic reads 0.04-0.05 with peak control,
0.00-0.01 without), 0.13-0.21 under the GUI's optional 101-tap TX filter, 0.33-0.38 behind a
300-2700 Hz IF filter (every AWGN frame "fading"), 0.15-0.21 behind the gate's 500 Hz IF filter. An OFDM
session on a clean link ran as ITU Good: the follow's up-crossing floor and fading basis, the tone-ACK
staircase's fading column, the CW pick, the wire byte. The 2026-12-01 attempt (1 / (2 gamma_c M) on the
per-carrier SNR) over-corrected where the magnitude is Rician; the demodulator gates that made it
dangerous were deleted 2026-12-04 (no demodulator code reads the index: replay below).

**What changed.**
- `src/ofdm/fading_index.hpp` (new). A frame's READING is the lag-1 across-carrier autocovariance of
  the LTS carrier powers P_k = |X_k|^2 over the squared mean signal power, c = C1 / m^2, m = mean(P) -
  s2, index = sqrt(max(0, c)) / 2. X_k = H_k + e_k with e independent between FFT bins, so noise - and
  the clip distortion on the LTS, and any white static ripple - has zero cross-covariance: no Rician or
  high-SNR approximation, no SNR input. The sample-mean subtraction's exact bias (-(v_a + v_b)/n +
  sum v / n^2 per pair, v_k = 2 P_k s2 - s2^2) is added back (unbiased at 0 dB per carrier: mean c
  +0.007 +- 0.021 where it was -0.056). Fading is smooth over one 46.9 Hz carrier (two paths tau apart:
  rho(1) = 0.99 / 0.96 / 0.83 for ITU Good / Moderate / Poor). Its noise variance is
  sum v_k v_{k+1} / pairs^2 / m^4. Scale: amplitude-equivalent (power CV / 2), the MC-DPSK temporal and
  16-FSK convention and the scale of `kFading*Max`. (The power-domain moment debias
  Var(P) - 2 s2 Pbar + s2^2 was measured too: unbiased, but it keeps the white clip-distortion floor
  (0.05) and its spread at 0-3 dB is wider - p90 0.27 / 0.19 against 0.15 / 0.11.)
- `SessionIndex` (same header), hosted in the `StreamingDecoder` (`sessionFadingIndex`,
  `streaming_sync_acquisition.cpp`). (1) STATIC PROFILE: each reading is taken on P_k / S_k, S_k the mean
  frame-normalized carrier power of the evidence frames at least one ITU Good design coherence
  time (4.23 s) older than the frame measured; a carrier the static response puts below the noise is
  left out. Those frames are decorrelated from the measured one, so dividing by them cannot cancel its
  fade (their residual fading only adds, and fades out as the session goes on); until one exists the
  frame is read on its own (a static response then reads as fading: conservative). (2) POOL: the
  published index is the inverse-variance mean of the evidence readings of the last
  `kConnectWireSnrFreshTcMultiple` coherence times (12.7 s; once a profile exists only readings taken
  against one), and it is NaN - unmeasured - unless the pool resolves the boundary:
  (2 kFadingAwgnMax)^2 >= 1.645 SE. Near the OFDM floor one frame cannot (a gate ITU Good 5 dB recording
  reads -4..+6 dB per carrier per symbol, p10-p90; deep flat fades bury the selectivity in noise):
  unpooled, half its members read AWGN. `noteFadingIndex(NaN)` clears the decoder's valid flag, so
  every consumer sees NaN and keeps its last measurement (each already treats NaN as unmeasured).
  EVIDENCE is a real LTS pair (chi >= `lts_cfo::kEvidenceChi`, P_fa 1e-3 on noise, faded or not) or a
  decoded frame, not a decoded frame only: near the floor the frames that decode are the ones without
  deep notches - a decoded-only pool (the first build of this change) published ITU Poor 3 dB as AWGN on
  15 of 15 frames through the production receiver. Nor is it gated on the LTS timing estimate: its phase
  slope carries the channel's mean delay
  (ITU Poor put 3 of 5 decoded members of a gate recording past the meter's 24 samples). Reset with the
  Doppler-coherence estimator, on the decode thread; each LTS taken once by a process-wide serial (the
  demodulator is rebuilt per configure).
- `channel_equalizer_lts.cpp`: the magnitude-CV block replaced; s2 = the LTS pair difference with the
  pair's common phase removed; the frame's carrier powers by logical carrier (data and pilot carriers)
  published through `OFDMDemodulator::getLastLtsPowers` / `IWaveform::getLastLtsPowers`; lab trace
  `event=lts_fading_snapshot` under ULTRA_PHY_DIAG_LOG. Every decoder fading note (burst members,
  decoded data frames, handshake frames, the burst diag) carries the session value.
- `kFadingAwgnMax` 0.15 -> **0.13**: the balanced-error boundary of the measured distributions below
  (pooled readings, no resolution gate: 0.13, 2.3 % balanced per-frame error wideband; with the gate at
  0.13 the optimum is 0.14 at 1.6 %). The old index's best possible boundary on the same frames (0.235)
  erred on 22 %. `kFadingGoodMax` keeps its MC-DPSK-calibrated 0.76: the OFDM index's Good, Moderate
  and Poor overlap completely (medians 0.25-0.30; that axis is the Doppler-coherence verdict's) and
  never reach it. `isNearAwgnOFDM` reads `kFadingAwgnMax` (it had its own 0.15);
  `recommendWaveformAndRate`'s three identical OFDM branches keyed on 0.15 / 1.10 merged.
- Deleted: the `isFading()` family (`Connection`, `ModemEngine`, `IWaveform`, `MCDPSKWaveform`,
  `MultiCarrierDPSKDemodulator`): "> 0.65" tests with no caller.
- `tools/fading_index_sweep` (new): one session per cell through the production modem (peak control,
  peak-limited TX, CFO 7.3 Hz, optional TX / IF filter), one persistent channel and connected decoder
  per session, 24 frames ~3.1 s apart.

**Consumers** (all read the decoder-published value, now the session index): `Connection::setChannelQuality`
-> `fading_index_` (CW pick `recommendCWCountForChannel` / `isNearAwgnOFDM`, `retxTroughDopplerHz`
and the pool's Tc, the wire byte `wireFadingIndex` - display only at the peer) and the connect pool's
OFDM_BROADBAND readings -> `follow_spell_fading_` (the follow's up-crossing class: fading basis,
`ofdmFollowFloorShiftDb`, ladder column); the tone-ACK staircase (`fading_present`, OFDM sources only);
the GUI labels. The entry pick at CONNECT reads the MC-DPSK index (handshake pool), unchanged; against
the new boundary it reads AWGN 0.15 / 0.11 / 0.08 / 0.08 / 0.09 at -6 / 0 / 5 / 10 / 20 dB, ITU Good
0.39-0.52 and Moderate 0.54-0.61 (`tools/lowsnr_floor --connect`, 12 trials, means), and the entry
applies `entryClassificationFadingIndex`'s 0.129 / sqrt(N) shrink first.

**Measured.** `tools/fading_index_sweep`, 5 seeds x 24 frames per cell (3 at 500 Hz behind the IF filter
and at 500 Hz 25-30 dB), gate TX chain, CFO 7.3 Hz. The new index is replayed offline on the SAME LTS
powers the baseline build logged (paired; the replica of `SessionIndex` treats every frame as evidence),
and confirmed on the production path by a 3-seed sweep of the final build (below). Cells: median
(AWGN: p90 / fading: p10) and the share misclassified at the boundary (old 0.15, new 0.13); "pub" = the
share of frames the new index publishes (the rest: unmeasured).

**wide, OLD index (magnitude CV - 0.25/(SNR M)), boundary 0.15** - median (AWGN: p90 / fading: p10) misclassified%

| cell | 0 dB | 3 dB | 5 dB | 8 dB | 10 dB | 15 dB | 20 dB | 25 dB | 30 dB |
|---|---|---|---|---|---|---|---|---|---|
| awgn | 0.23 (0.34) 81% | 0.19 (0.23) 72% | 0.16 (0.20) 67% | 0.12 (0.15) 12% | 0.11 (0.13) 0% | 0.07 (0.09) 0% | 0.06 (0.07) 0% | 0.05 (0.06) 0% | 0.05 (0.05) 0% |
| good | 0.33 (0.22) 2% | 0.33 (0.22) 0% | 0.32 (0.23) 3% | 0.34 (0.21) 3% | 0.34 (0.20) 3% | 0.34 (0.17) 4% | 0.34 (0.17) 9% | 0.34 (0.16) 9% | 0.34 (0.16) 9% |
| moderate | 0.32 (0.21) 0% | 0.33 (0.21) 1% | 0.34 (0.21) 1% | 0.35 (0.19) 4% | 0.36 (0.19) 7% | 0.36 (0.17) 7% | 0.36 (0.16) 8% | 0.36 (0.16) 8% | 0.36 (0.15) 10% |
| poor | 0.33 (0.24) 2% | 0.35 (0.22) 0% | 0.36 (0.23) 0% | 0.35 (0.20) 1% | 0.35 (0.19) 1% | 0.36 (0.18) 5% | 0.35 (0.18) 8% | 0.35 (0.17) 8% | 0.35 (0.17) 8% |
| awgn +ssb |  | 0.38 (0.41) 100% | 0.37 (0.39) 100% |  | 0.35 (0.36) 100% |  | 0.33 (0.34) 100% |  | 0.33 (0.34) 100% |
| awgn +txf |  | 0.21 (0.27) 88% | 0.19 (0.24) 90% |  | 0.16 (0.18) 66% |  | 0.13 (0.14) 0% |  | 0.13 (0.13) 0% |
| good +ssb |  | 0.46 (0.39) 0% | 0.47 (0.39) 0% |  | 0.49 (0.38) 0% |  | 0.49 (0.37) 0% |  | 0.49 (0.37) 0% |
| good +txf |  | 0.35 (0.25) 1% | 0.35 (0.24) 3% |  | 0.36 (0.23) 2% |  | 0.37 (0.20) 2% |  | 0.37 (0.20) 3% |
| moderate +ssb |  | 0.47 (0.39) 0% | 0.48 (0.38) 0% |  | 0.49 (0.38) 0% |  | 0.49 (0.37) 0% |  | 0.50 (0.36) 0% |
| moderate +txf |  | 0.35 (0.23) 0% | 0.36 (0.22) 0% |  | 0.38 (0.21) 2% |  | 0.38 (0.19) 3% |  | 0.37 (0.18) 3% |

**wide, NEW index (lag-1 + static profile), boundary 0.13, every frame** - median (AWGN: p90 / fading: p10) misclassified%

| cell | 0 dB | 3 dB | 5 dB | 8 dB | 10 dB | 15 dB | 20 dB | 25 dB | 30 dB |
|---|---|---|---|---|---|---|---|---|---|
| awgn | - | 0.00 (0.06) 0% [88% pub] | 0.00 (0.06) 0% [96% pub] | 0.00 (0.04) 0% | 0.00 (0.03) 0% | 0.00 (0.02) 0% | 0.01 (0.01) 0% | 0.01 (0.01) 0% | 0.01 (0.01) 0% |
| good | 0.36 (0.36) 0% [4% pub] | 0.30 (0.18) 0% [59% pub] | 0.29 (0.20) 0% [85% pub] | 0.30 (0.22) 0% [99% pub] | 0.30 (0.22) 0% [97% pub] | 0.29 (0.22) 0% [99% pub] | 0.30 (0.22) 0% | 0.30 (0.22) 0% | 0.30 (0.21) 0% |
| moderate | 0.23 (0.18) 0% [11% pub] | 0.28 (0.21) 2% [52% pub] | 0.28 (0.22) 4% [82% pub] | 0.28 (0.22) 1% [92% pub] | 0.28 (0.23) 2% [97% pub] | 0.28 (0.24) 1% [99% pub] | 0.28 (0.24) 1% [99% pub] | 0.28 (0.24) 1% | 0.29 (0.22) 1% |
| poor | 0.19 (0.19) 0% [2% pub] | 0.25 (0.18) 2% [67% pub] | 0.28 (0.20) 0% [89% pub] | 0.27 (0.17) 0% [98% pub] | 0.26 (0.17) 3% [99% pub] | 0.27 (0.18) 3% | 0.26 (0.18) 3% | 0.25 (0.18) 3% | 0.25 (0.18) 4% |
| awgn +ssb |  | 0.00 (0.11) 7% [88% pub] | 0.00 (0.10) 8% [98% pub] |  | 0.00 (0.07) 8% |  | 0.02 (0.04) 8% |  | 0.03 (0.06) 8% |
| awgn +txf |  | 0.00 (0.11) 4% [82% pub] | 0.00 (0.08) 0% [94% pub] |  | 0.01 (0.05) 0% |  | 0.01 (0.02) 0% |  | 0.01 (0.01) 0% |
| good +ssb |  | 0.30 (0.22) 0% [58% pub] | 0.32 (0.21) 0% [88% pub] |  | 0.30 (0.22) 0% [99% pub] |  | 0.34 (0.25) 0% |  | 0.35 (0.20) 0% |
| good +txf |  | 0.30 (0.25) 0% [49% pub] | 0.29 (0.24) 0% [78% pub] |  | 0.29 (0.23) 0% [97% pub] |  | 0.29 (0.22) 0% |  | 0.30 (0.22) 0% |
| moderate +ssb |  | 0.29 (0.24) 0% [61% pub] | 0.29 (0.24) 0% [82% pub] |  | 0.28 (0.23) 0% [97% pub] |  | 0.30 (0.24) 0% |  | 0.29 (0.23) 0% [99% pub] |
| moderate +txf |  | 0.28 (0.19) 0% [47% pub] | 0.29 (0.23) 2% [82% pub] |  | 0.29 (0.24) 1% [96% pub] |  | 0.28 (0.24) 0% [99% pub] |  | 0.29 (0.23) 0% |

**narrow, OLD index (magnitude CV - 0.25/(SNR M)), boundary 0.15** - median (AWGN: p90 / fading: p10) misclassified%

| cell | 0 dB | 3 dB | 5 dB | 8 dB | 10 dB | 15 dB | 20 dB | 25 dB | 30 dB |
|---|---|---|---|---|---|---|---|---|---|
| awgn | 0.00 (0.00) 0% | 0.00 (0.00) 0% | 0.00 (0.00) 0% | 0.00 (0.05) 0% | 0.05 (0.07) 0% | 0.08 (0.09) 0% | 0.09 (0.09) 0% | 0.09 (0.09) 0% | 0.09 (0.09) 0% |
| good | 0.07 (0.00) 56% | 0.05 (0.00) 61% | 0.08 (0.00) 64% | 0.10 (0.00) 66% | 0.11 (0.00) 63% | 0.13 (0.08) 57% | 0.14 (0.09) 57% | 0.13 (0.09) 61% | 0.13 (0.09) 61% |
| moderate | 0.27 (0.00) 35% | 0.24 (0.00) 36% | 0.23 (0.00) 36% | 0.23 (0.09) 30% | 0.24 (0.09) 27% | 0.24 (0.12) 22% | 0.25 (0.13) 18% | 0.29 (0.13) 15% | 0.29 (0.13) 15% |
| poor | 0.35 (0.14) 11% | 0.35 (0.06) 11% | 0.36 (0.07) 16% | 0.35 (0.11) 14% | 0.36 (0.13) 12% | 0.37 (0.16) 9% | 0.38 (0.17) 8% | 0.37 (0.16) 10% | 0.38 (0.16) 10% |
| awgn +if500 |  | 0.15 (0.19) 49% | 0.17 (0.20) 83% |  | 0.20 (0.21) 100% |  | 0.21 (0.22) 100% |  | 0.21 (0.22) 100% |
| good +if500 |  | 0.21 (0.03) 19% | 0.21 (0.08) 19% |  | 0.23 (0.18) 4% |  | 0.23 (0.20) 0% |  | 0.24 (0.20) 0% |
| moderate +if500 |  | 0.31 (0.16) 10% | 0.32 (0.19) 4% |  | 0.31 (0.21) 3% |  | 0.33 (0.23) 0% |  | 0.33 (0.23) 0% |

**narrow, NEW index (lag-1 + static profile), boundary 0.13, every frame** - median (AWGN: p90 / fading: p10) misclassified%

| cell | 0 dB | 3 dB | 5 dB | 8 dB | 10 dB | 15 dB | 20 dB | 25 dB | 30 dB |
|---|---|---|---|---|---|---|---|---|---|
| awgn | 0.00 (0.08) 0% | 0.00 (0.05) 0% | 0.00 (0.04) 0% | 0.00 (0.03) 0% | 0.00 (0.02) 0% | 0.00 (0.01) 0% | 0.00 (0.01) 0% | 0.00 (0.00) 0% | 0.00 (0.00) 0% |
| good | 0.09 (0.00) 71% [81% pub] | 0.11 (0.04) 55% [97% pub] | 0.11 (0.05) 54% [99% pub] | 0.12 (0.05) 54% | 0.12 (0.05) 55% | 0.12 (0.05) 56% | 0.12 (0.05) 55% | 0.10 (0.04) 60% | 0.10 (0.04) 60% |
| moderate | 0.21 (0.12) 13% [79% pub] | 0.21 (0.13) 11% [92% pub] | 0.21 (0.13) 12% [98% pub] | 0.21 (0.13) 11% [98% pub] | 0.22 (0.13) 12% | 0.22 (0.13) 13% | 0.22 (0.13) 12% | 0.22 (0.13) 12% | 0.22 (0.13) 11% |
| poor | 0.26 (0.07) 17% [66% pub] | 0.28 (0.13) 11% [87% pub] | 0.29 (0.14) 9% [93% pub] | 0.30 (0.17) 7% [95% pub] | 0.31 (0.17) 6% [96% pub] | 0.31 (0.16) 6% [96% pub] | 0.31 (0.17) 6% [96% pub] | 0.30 (0.12) 13% [96% pub] | 0.30 (0.11) 13% [96% pub] |
| awgn +if500 |  | 0.02 (0.06) 0% | 0.00 (0.05) 0% |  | 0.01 (0.03) 0% |  | 0.01 (0.02) 0% |  | 0.00 (0.01) 0% |
| good +if500 |  | 0.11 (0.00) 61% [96% pub] | 0.11 (0.03) 64% |  | 0.11 (0.04) 62% |  | 0.11 (0.04) 61% |  | 0.11 (0.04) 60% |
| moderate +if500 |  | 0.22 (0.13) 12% [93% pub] | 0.22 (0.13) 12% [96% pub] |  | 0.23 (0.13) 10% [99% pub] |  | 0.23 (0.13) 10% |  | 0.23 (0.14) 10% |

Reading them. Wideband: AWGN is never published as fading except behind the IF filter in a session's
first coherence time (7-8 %, before the profile exists; 0-1 % after it); fading is read as AWGN on
0-4 % of the published frames (old: 0-10 %); 0 dB is mostly unpublished (unmeasured), 3 dB half to 90 %
published (the sweep's frames are 3.1 s apart, so its pool holds ~4; a burst's members, 0.7-1.5 s apart,
pool 8-18). The best boundary the old index could have had (0.235) erred on 22 % of the frames (balanced);
the new index at 0.13 on 2.3 % (pooled readings, no resolution gate; ~1.6 % of the published frames).
500 Hz: the static IF-filter response no longer reads as fading (AWGN 49-100 % -> 0 %), and with it ITU
Good mostly reads AWGN (54-71 % of its frames, median 0.10-0.12): 500 Hz of a two-path 0.5 ms channel is
a quarter of its ripple period, so it fades nearly flat, which this index is blind to by construction.
Without the IF filter the old index read 500 Hz Good as AWGN as often (56-66 %); with it, the filter's
static shape had made it read "fading" (0-19 % misread). The 500 Hz distributions alone would put the
boundary at 0.055 (6.6 % balanced error); the shared 0.13 is the wideband one.

Gate recordings (the replay corpus' bravo bundles through both builds' ULTRA_PHY_DIAG_LOG, the burst
members' published index):

| bundle (bravo) | members | old median | old >= 0.15 | new published | new median | new >= 0.13 |
|---|---|---|---|---|---|---|
| nb_awgn0 | 10 | 0.31 | 8/10 | 4/10 | 0.10 | 1/4 |
| nb_awgn20_cfo7 | 6 | 0.20 | 6/6 | 6/6 | 0.01 | 0/6 |
| nb_good10 | 8 | 0.22 | 7/8 | 7/8 | 0.07 | 2/7 |
| nb_moderate20 | 6 | 0.23 | 6/6 | 6/6 | 0.33 | 6/6 |
| wb_awgn20_cfo7 | 8 | 0.10 | 0/8 | 8/8 | 0.00 | 0/8 |
| wb_awgn3 | 34 | 0.24 | 29/34 | 18/34 | 0.01 | 0/18 |
| wb_dip0 | 13 | 0.08 | 0/13 | 13/13 | 0.02 | 0/13 |
| wb_good10_cfo7 | 16 | 0.34 | 16/16 | 13/16 | 0.22 | 10/13 |
| wb_good20_cfo7 | 12 | 0.37 | 11/12 | 11/12 | 0.51 | 11/11 |
| wb_good5 | 30 | 0.42 | 30/30 | 10/30 | 0.34 | 10/10 |
| wb_moderate15 | 8 | 0.32 | 8/8 | 7/8 | 0.25 | 7/7 |
| wb_poor15 | 5 | 0.30 | 4/5 | 5/5 | 0.35 | 4/5 |

Production path (`fading_index_sweep` on the final build, decoder-published values, seeds 1/7920/15839):

| cell | frames | published | median | misclassified |
|---|---|---|---|---|
| narrow awgn 10 dB | 72 | 72 | 0.00 | 0/72 |
| narrow good 10 dB | 72 | 72 | 0.10 | 44/72 |
| narrow awgn 20 dB +if500 | 72 | 72 | 0.01 | 0/72 |
| narrow good 20 dB +if500 | 72 | 72 | 0.11 | 44/72 |
| wide awgn 3 dB | 72 | 65 | 0.00 | 0/65 |
| wide awgn 10 dB | 72 | 72 | 0.00 | 0/72 |
| wide awgn 20 dB | 72 | 72 | 0.01 | 0/72 |
| wide good 3 dB | 72 | 45 | 0.28 | 0/45 |
| wide good 10 dB | 72 | 67 | 0.29 | 0/67 |
| wide good 20 dB | 72 | 69 | 0.29 | 0/69 |
| wide moderate 3 dB | 72 | 46 | 0.30 | 3/46 |
| wide moderate 10 dB | 72 | 68 | 0.28 | 2/68 |
| wide moderate 20 dB | 72 | 70 | 0.28 | 1/70 |
| wide poor 3 dB | 72 | 20 | 0.18 | 0/20 |
| wide poor 10 dB | 72 | 67 | 0.26 | 0/67 |
| wide poor 20 dB | 72 | 71 | 0.22 | 2/71 |
| wide awgn 5 dB +ssb | 72 | 69 | 0.00 | 6/69 |
| wide awgn 5 dB +txf | 72 | 68 | 0.00 | 0/68 |
| wide awgn 20 dB +ssb | 72 | 72 | 0.03 | 6/72 |
| wide awgn 20 dB +txf | 72 | 72 | 0.01 | 0/72 |
| wide good 5 dB +ssb | 72 | 54 | 0.29 | 0/54 |
| wide good 5 dB +txf | 72 | 54 | 0.29 | 0/54 |
| wide good 20 dB +ssb | 72 | 71 | 0.33 | 0/71 |
| wide good 20 dB +txf | 72 | 69 | 0.29 | 0/69 |

**Verification.** CTest `FadingIndex` (new): a flat channel's reading unbiased at 0/10/30 dB per
carrier; two-path snapshots above the boundary; a static response reads fading on the first frame and
AWGN once the profile reads it; independent and slow fading under a static response not hidden
(>= 0.85x the response-free reading); carriers below the noise left out; at 5 dB per carrier one frame
unresolved, the pool AWGN / fading correctly; the production receiver with the TX filter and a
300-2700 Hz IF filter: AWGN 5 / 20 dB below `kFadingAwgnMax`, ITU Good / Moderate 20 dB above.
`ConnectionPolicy` pins the classifier and `isNearAwgnOFDM` to the constant. Full CTest (all but TncScenario / OtasimServeSmoke / UltraGuiOtaClient / UltraTncSimAudio): 130 / 130 pass. Replay corpus:
IDENTICAL on all 30 bundles (fingerprints of 973163c7 vs this change): no decode path reads the index; what changes is the index the decoder hands the protocol (table above).

## 2026-12-05: delete the pilot-residual SNR block that could never run

`updateChannelEstimate` (`channel_equalizer_pilot.cpp`) carried 55 lines of pilot-residual SNR estimation gated on `fading_index < kPilotSNRFadingLimit`, with the limit at 0. A fading index is never negative, so the block never ran. Deleted, along with its count in the "Pilot quality" log line.
- **Verification:** replay corpus identical on all 30 bundles; ctest passes.

## 2026-12-05: A CFO step is proven by the frame that failed (BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION, INV-CFO-007)

**What broke.** GUI gate, OFDM_NARROW (`--rx-filter 1250-1750`), AWGN 10 dB, 2 KB, `--cfo-hz 7.3
--cfo-step 40:11.3`: FAIL, 14 retransmission timeouts, seeds 42 and 43, on main and the build
before. After the step the receiver logged, for every frame: `STRUCTURE sync ... resid_cfo=+3.90 Hz
(known 7.3)`, `Full-anchor CFO: warm 7.30 Hz kept (chirp read 7.30 Hz)`, `LTS residual CFO 3.96 Hz NOT
applied (certified prior; ... sigma=0.10 Hz)`, `CPE residual CFO +3.98 +- 0.02 Hz`: three readings
agreeing at 25-40 sigma, none acted on. On air: rig drift, a clarifier touch.

**Root cause (code, 9205ddd8).**
- A certified CFO never moves at the LTS stage, by design: `lts_cfo::frameCorrection` returns
  `CertifiedPrior` for any reading (`src/ofdm/lts_cfo_update.hpp:190`; the prior's state is set per
  frame at `streaming_ofdm_decode.cpp:292`, `setCfoPriorCertified(cfo_tracker_.pilotSeeded())`).
- The only path that moves a certified value by more than the 1 Hz drift clamp is the chirp step
  rule (`CFOTracker::confirmStepLocked`, `cfo_tracker.cpp:61/126`), fed only from
  `StreamingDecoder::syncCfoForAcceptedSync` (`streaming_sync_acquisition.cpp:1325`). A warm 500 Hz
  group start has no chirp: the structure detector finds it and reports the CFO it SEARCHED at as
  `cfo_hz` ("chirp read 7.30"); its own measurement (`measured_cfo_hz`, `ofdm_chirp_waveform.cpp:900`)
  is used only by an unestablished tracker (`streaming_sync_acquisition.cpp:1307`).
- A decoded control frame's CPE measurement does correct a certified value
  (`certifyControlFrameCfo`), but only after its CRC passes; the 500 Hz descriptor 4 Hz off does
  not decode (17 % of the 23.4 Hz carrier spacing: ICI ~10 dB below the signal, EVM -9 dB). Burst
  members feed back only `estimatedCFO()` (= the CFO they ran at; `streaming_burst_interleave.cpp:917`).
- So no CRC was ever asked about the new CFO, and every frame of the session failed.

**Fix.** The frame that failed asks its own CRC. A connected OFDM frame that fails at the tracked
CFO while its own LTS pair reads a CFO its prior cannot explain is demodulated once more at prior +
r; a CRC pass there proves the step (`CFOTracker::adoptDecodedStep`: the new value becomes the
measurement and the session reference, the old certificate and chirp readings are dropped).
- Hypothesis (`lts_cfo::stepHypothesisHz`, computed in the LTS stage and carried as
  `cpe_cfo::FrameMeasurement::lts_step_cfo_hz`): exactly the readings the stage did NOT apply - a
  certified prior, or a reading beyond an uncertified prior's support - that are a real pair's
  (chi >= ln 1000), significant (|r| > t sigma_r) and beyond the prior's explanation,
  |r| - t sqrt(sigma_r^2 + sigma_D^2) > B, B = 0 certified, CP / (2 kappa) uncertified (the
  frame correction's own test and constants; t the t_(n-1) 3-sigma quantile, sigma_D 0.5 Hz the
  design channel's Doppler). Certified threshold ~1.7 Hz wideband, ~1.8-1.9 Hz at 500 Hz. The
  hypothesis is r itself (K = 1): after a step the old value says nothing about the new one.
- Sites: the control-first frame / burst descriptor (`retryControlFirstAtCfoStep`; the step is
  adopted before `certifyControlFrameCfo` stores, and may certify, the frame's value), each burst
  member (`retryBurstMemberAtCfoStep`: soft bits, pre-decode and metrics become the decoded
  demodulation's; a failed retry changes nothing), a lone frame after the sync recovery
  (`recoverFrameAtCfoStep`). Not a group-start data frame (decoded at group end; its next member
  proves the step). Same rule on both grids, no waveform branch.
- Cost: one extra demodulation + decode of a frame that already failed, once per frame per decode
  hypothesis. A frame that enters the control-first peek and is not a control frame (a lone DATA
  frame; never a marked group start or a member of a descriptor-declared group) can pay a 1-CW
  control retry before its data decode: measured wideband AWGN 10 dB QPSK R1/2 with a 2 Hz certified
  error, 26 of 60 such frames, all of which then decoded on the data path at the old CFO.
- The structure detector's `resid_cfo` is not offered separately: it is the rotation of the same
  LTS pair the frame's LTS stage measures next, with sigma_r and chi.
- `measure_ack_fer --certified-cfo-hz V` (the decoder holds V CERTIFIED while the channel's CFO
  differs; `StreamingDecoder::holdCertifiedCFOForTesting`) and a `# cfo_step redecodes= adopted=`
  stderr summary.

**Measured** (measure_ack_fer, `--geometry production --preroll-ms 200`, certified 7.3 Hz, channel
CFO 7.3 + error, 3 seeds {11, 23, 43} x 20 trials = 60 per cell; descriptor = `desc_light` (a full
chirp anchor whose chirp the tracker holds - beyond the 500 Hz chirp's 1.0 Hz bound - or keeps
warm), data = `data4_full`). Decoded, base -> fix (one number = identical):

| case | rung | frame | 0 Hz | +1 | +2 | +3 | +4 | +6 | +10 |
|---|---|---|---|---|---|---|---|---|---|
| 500 Hz AWGN 10 | QPSK R2/3 | data frame | 60 | 60 | 0 -> 57 | 0 -> 60 | 0 -> 60 | 0 -> 60 | 0 -> 60 |
| 500 Hz AWGN 10 | QPSK R2/3 | descriptor | 60 | 60 | 60 | 0 -> 60 | 0 -> 60 | 0 -> 60 | 0 -> 60 |
| 500 Hz AWGN 20 | 8PSK R2/3 | data frame | 60 | 60 | 0 -> 60 | 0 -> 60 | 0 -> 60 | 0 -> 60 | 0 -> 60 |
| 500 Hz AWGN 20 | 8PSK R2/3 | descriptor | 60 | 60 | 60 | 0 -> 60 | 0 -> 60 | 0 -> 60 | 0 -> 60 |
| 500 Hz Good 10 | QPSK R1/2 | data frame | 59 | 59 | 0 -> 44 | 0 -> 54 | 0 -> 52 | 0 -> 52 | 0 -> 51 |
| 500 Hz Good 10 | QPSK R1/2 | descriptor | 60 | 60 | 53 -> 57 | 0 -> 57 | 0 -> 58 | 0 -> 59 | 0 -> 58 |
| 500 Hz Moderate 20 | QPSK R2/3 | data frame | 60 | 60 | 0 -> 52 | 0 -> 60 | 0 -> 60 | 0 -> 60 | 0 -> 59 |
| 500 Hz Moderate 20 | QPSK R2/3 | descriptor | 60 | 60 | 37 -> 58 | 0 -> 59 | 0 -> 60 | 0 -> 60 | 0 -> 57 |
| wideband AWGN 10 | QPSK R1/2 | data frame | 60 | 60 | 60 | 0 -> 59 | 0 -> 60 | 0 -> 60 | 0 -> 60 |
| wideband AWGN 10 | QPSK R1/2 | descriptor | 60 | 60 | 60 | 60 | 51 -> 60 | 0 -> 60 | 0 -> 60 |
| wideband AWGN 20 | QAM16 R2/3 | data frame | 60 | 60 | 0 -> 60 | 0 -> 60 | 0 -> 60 | 0 -> 60 | 0 -> 60 |
| wideband AWGN 20 | QAM16 R2/3 | descriptor | 60 | 60 | 60 | 60 | 60 | 0 -> 60 | 0 -> 60 |
| wideband Good 10 | QPSK R1/2 | data frame | 57 | 56 | 25 -> 30 | 0 -> 42 | 0 -> 52 | 0 -> 54 | 0 -> 52 |
| wideband Good 10 | QPSK R1/2 | descriptor | 57 | 58 | 55 | 50 -> 51 | 13 -> 50 | 0 -> 57 | 0 -> 57 |
| wideband Moderate 20 | QPSK R2/3 | data frame | 60 | 59 | 18 -> 53 | 0 -> 59 | 0 -> 60 | 0 -> 60 | 0 -> 58 |
| wideband Moderate 20 | QPSK R2/3 | descriptor | 60 | 60 | 60 | 58 -> 60 | 47 -> 60 | 0 -> 60 | 0 -> 60 |

Errors 0 and 1 Hz: all 96 runs identical run for run (sync / decode / CRC / pass), no re-decode
fired (fading included). No run anywhere decoded fewer frames with the fix (336 paired runs). The
wideband had the same lock: a 2-3 Hz error killed QPSK/16QAM data frames and a 6-10 Hz error the
descriptor too (beyond the CPE's capture; the chirp rule needs two chirps a warm burst does not
carry). The fading cells below the error-0 reference are frames whose re-decode at the reading also
failed (the reading carries the fade's own frequency); in a session the first proven step moves the
tracker and later frames start from it.

**Burst groups** (`burst_chunk`, the file path; fresh decoder per group holding 7.3 Hz certified,
3 seeds x 8 groups; frames recovered base -> fix, complete groups in brackets):
- descriptor-led, 500 Hz AWGN 10 QPSK R2/3 (2-frame groups): +2 Hz 48 -> 48 (no re-decode: the
  descriptor decodes and its CPE corrects the CFO, as before); +4 Hz 0 -> 48 [0 -> 24]; +6 Hz 0 -> 48
  [0 -> 24]; Moderate 20 +4 Hz 0 -> 46 [0 -> 22]; 0 Hz 48 = 48 on both channels, no re-decode.
- descriptor-led, wideband AWGN 20 16QAM R2/3 (8-frame groups): +2 / +3 / +4 Hz 192 = 192 (the
  descriptor's CPE already corrects them), +6 Hz 0 -> 192 [0 -> 24]; Good 10 QPSK R1/2 +4 Hz 102 ->
  180 of 192 [11 -> 18], 0 Hz 184 = 184.
- descriptorless (`ULTRA_MEASURE_BURST_FULL_ANCHOR=1`, the member retry): 500 Hz +4 Hz 0 -> 24 of 48,
  wideband 16QAM +3 / +4 Hz 0 -> 168 of 192 - every group but its group-start frame (decoded at
  group end, not retried; in a session only the first group after the step pays it); 0 Hz identical.

**Uncertified prior beyond the LTS stage's support** (`--session-cfo-hz` = channel + 4 Hz at 500 Hz,
+8 Hz wideband: refused by `frameCorrection` since BUG-LTS-CFO-PHANTOM-BOUND-NO-SIGMA - the "watch it"
of that entry; QPSK R1/2, 3 seeds x 20; base -> fix): 500 Hz descriptors 11 -> 60 (AWGN 10),
19 -> 60 (Good 10), 14 -> 60 (Moderate 20), data frames 3 -> 60, 11 -> 57, 14 -> 60; wideband
descriptors 1 -> 59, 20 -> 57, 3 -> 60, data frames 2 -> 60, 5 -> 54, 2 -> 60. Prior = channel:
36 / 36 runs identical.

**Replay corpus** (`tools/replay_corpus.sh`, 30 bundles: wideband, MC-DPSK and 500 Hz, all at a static
CFO): identical, every bundle the same frame sequence (no bundle carries a CFO step).

**CTest** (`-E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`): 129/129.

**Tests.** CTest `LtsCfoUpdate` §7 (the hypothesis: GUI case +3.96 Hz -> offered; applied or
explained readings, no pair evidence -> none; Monte Carlo 500 Hz: a right certified prior with
Gaussian Doppler 0.06 % of frames, a true 4 Hz step 100 %), `StreamingConfig`
`test_certified_cfo_step_adopted_only_on_crc_pass` (500 Hz descriptor, AWGN 20, 3 seeds: certified
= link -> no re-decode; +4 Hz -> one re-decode, step adopted, tracked and reference 11.3 Hz; +4 Hz
with the codeword silenced -> re-decode fails, certified value kept; +0.7 Hz on a failed frame -> no
re-decode). GUI race: pending (operator).

## 2026-12-05 (follow-up): OFDM anchors and 500 Hz false locks no longer read as PINGs (BUG-PING-OFDM-ANCHOR, BUG-NB-CHIRP-FALSE-LOCK-NONSTATIONARY)

**What broke.** Two regressions of the spectral PING verdict (entry below), measured on its bench:
(1) an idle station hearing a third party's chirp-anchored OFDM burst called it a PING (and StationCore
keys a PONG on it, `station_core.cpp:148`) MORE often than the old RMS test: 80m QRN at 0 / 3 / 6 / 10 dB
19 13 12 2 -> 26 21 15 4 of 30, 40m power line 28 19 4 1 -> 30 29 8 2, AWGN 6 dB 0 -> 2. Its payload
concentrates nowhere the DPSK / 16-FSK tests look, and the broadband guard (the training span's quietest
5 ms over the silence's median) cannot separate a frame at -3..0 dB average in-band (a peak-normalized
"0-3 dB" OFDM frame) from a bed that ebbs and swells. (2) At 500 Hz, re-armed after a PONG, a CONNECT at
6-10 dB was PINGed while on the air on 1-5 of 30 trials (base 0). Traced (seed 1047520): the lock was NOT
inside the CONNECT - both chirp halves were noise peaks (up 0.13-0.16, the pair's gap error -7890 samples,
CFO -41 Hz) found while the CONNECT's real up chirp was ENTERING the 2.5 s search buffer; the "training"
was noise and the "window" held the CONNECT chirp's first 140 ms, which no DPSK test reads at any CFO
(so a CFO scan of the concentration test would not have caught it). The old RMS test happened to see the
chirp's energy in the window. The root cause is the detector: `ChirpSync::detectChirpTemplateFFT`
normalizes each lag by its own window's energy, and took ONE noise reference - the median over all lags
(`noiseReferencedCorrelationFloor`, once-an-hour false-lock level). Lags whose windows hold the incoming
chirp's leading edge (energy the template does not match there) read low, the median fell, and noise-only
lags elsewhere cleared it (on band-limited noise behind the 500 Hz IF filter the floor is ~0.17 for the
1000 ms chirp; the locks were at 0.13-0.16).

**Fix.**
- **Detector (INV-CHIRP-CFAR-001).** The best lag must also clear the floor measured at its own lag: the
  cells within a quarter template on each side (windows sharing >= 3/4 of the peak's samples; T B / 4
  independent cells per side), each side's Rayleigh floor at the same once-an-hour level, the GREATER
  of the two (greatest-of CFAR: next to the edge of the incoming chirp the side reaching into it reads low
  too - a two-sided reference still let 2 / 60 through). The buffer's floor still applies: this only
  refuses a peak the old floor accepted, where its neighbourhood reads noisier than the buffer's median.
  A real chirp's neighbourhood reads quieter on both sides (its own energy is in those windows).
  Rejected alternative: scanning the concentration test over the CFO hypotheses the false lock allows -
  the window held a chirp, not a payload, and every hypothesis added raises the test's threshold.
- **OFDM anchor test (INV-PING-SPECTRAL-001 item 6).** An OFDM_CHIRP anchor uses the wideband MC-DPSK
  chirp, so the same lock puts its two identical LTS symbols (CP included, L = N + CP = 1120 samples) at
  the training start. `ping_gap_spectral::ltsPairStatistic`: correlators A_k over [ts + 48, + 1024) and
  B_k one symbol later at the 59 carriers + the chirp CFO; under the pair B_k = A_k e^{j 2 pi cfo L / fs}
  on every carrier whatever the channel, under noise the phasors u_k = B_k conj(A_k) / |B_k A_k| are iid
  uniform (rectangular correlators at whole-bin spacing: independent, circular; any level or spectrum;
  a crash in one window too). Rayleigh's test, Z = |sum u_k|^2 / n, P(Z >= z) <= e^-z (Monte Carlo at
  n = 59: 7.9e-4 at z = 7 against 9.1e-4); threshold ln(3 / 1e-3) = 8.0, the third share of the verdict's
  1e-3 false-alarm budget (DPSK, 16-FSK, OFDM: their thresholds move from alpha/2 to alpha/3). Like the
  broadband guard it judges only frames whose training does not visibly show: a PING's 8 tones, which
  restart each symbol, line phasors up at some lock errors (a clean PING read up to Z 8.3 over timing
  errors to 96 samples and CFO errors to 50 Hz; 3.9 at most within 48 samples and 2.4 Hz).
  A frame that reads as an LTS pair is neither a noise gap nor a silent window. The grid is chosen in
  `planFor` from the production OFDM presets whose anchor chirp equals the profile's (sweep and
  duration): wideband `presets::balanced()`; none at 500 Hz, whose OFDM anchor sweeps 500 ms against the
  MC-DPSK chirp's 1000 ms (and is not PINGed, base or now: the new narrow `ofdm` bench rows).
  Rejected: a CP test over the window's symbols - a steady tone or a power-line harmonic is coherent at
  lag N in EVERY symbol (a phasor per cell per symbol: it outvotes the test), where the LTS pair gives
  it one phasor per carrier, once.

**Measured** (`tools/ping_verdict_bench`, as in the entry below; the full matrix re-run for 9205ddd8 /
008862aa / this change, same seeds, 30 trials per cell, 20 on ITU Good / Poor; the bench gained 500 Hz
OFDM_NARROW anchors, `--narrow --frames ofdm`). Counts of 30:

| Cell | 9205ddd8 | 008862aa | now |
|---|---|---|---|
| OFDM anchor heard idle, PINGed: 80m QRN, 0 / 3 / 6 / 10 dB | 19 13 12 2 | 26 21 15 4 | 8 7 1 0 |
| ... 40m power line | 28 19 4 1 | 30 29 8 2 | 12 1 0 0 |
| ... AWGN | 30 26 0 0 | 30 13 2 0 | 23 0 0 0 |
| ... after a PONG: 80m QRN / power line / AWGN, 0 / 3 / 6 / 10 dB | 17 14 12 4 / 27 23 4 0 / 30 30 0 0 | 24 21 11 4 / 29 28 10 0 / 28 19 1 1 | 8 3 1 0 / 8 0 0 0 / 18 0 0 0 |
| ... ITU Good / Poor, -6 / 0 / 5 / 15 dB (of 20) | 19 20 12 0 / 20 20 11 0 | 19 20 12 0 / 20 19 9 0 | 19 16 7 0 / 20 15 5 0 |
| ... -12 / -9 / -6 / -3 dB, 80m QRN (PINGs answered there) | 20 25 20 15 (20 26 21 17) | 29 29 28 25 (29 29 28 29) | 29 28 17 20 (29 29 28 29) |
| ... -12..-3 dB, power line (PINGs) | 23 25 28 27 (25 27 28 29) | 29 30 30 30 (30 30 29 30) | 29 30 28 25 (29 30 29 30) |
| ... -12..-3 dB, AWGN (PINGs) | 30 30 30 30 (30) | 30 30 30 30 (30) | 30 30 29 30 (30) |
| 500 Hz OFDM_NARROW anchor PINGed, every bed and SNR, fresh and after a PONG | 0 | - | 0 |
| 500 Hz after a PONG, CONNECT PINGed on the air, 6 / 10 dB: QRN, power line, AWGN | 0 0, 0 0, 0 0 | 1 4, 0 5, 4 5 | 0 0, 0 0, 0 0 |
| ... fast CONNECT PINGed (after it ended), 6 / 10 dB, QRN / power line / AWGN | 0 0 / 0 0 / 0 0 | 1 4 / 0 5 / 4 5 | 0 0 / 0 0 / 0 0 |
| ... CONNECTs decoded, 6 / 10 dB, QRN / power line / AWGN | 29 26 / 29 25 / 25 24 | 29 26 / 29 25 / 25 24 | 30 30 / 30 30 / 30 30 |
| ... PINGs answered, 6 / 10 dB, power line / AWGN | 29 25 / 25 24 | 29 30 / 29 29 | 30 30 / 30 30 |
| PING fresh, wideband, -12..10 dB: 80m QRN | 20 26 21 17 21 21 28 26 | 29 29 28 29 29 30 30 30 | 29 29 28 29 29 30 30 30 |
| ... power line / AWGN | 25-30 / 30 | 29-30 / 30 | 29-30 / 30 |
| PING after a PONG, wideband, 80m QRN | 16-23 of 20-27 counted | 28 29 30 29 30 30 30 30 | 28 28 30 29 30 30 30 30 |
| PING, 500 Hz, every bed, fresh / after PONG | 17-30 | 28-30 | 28-30 |
| CONNECTs (DBPSK, fast, 16-FSK) PINGed while on the air after a PONG, wideband, all beds, ITU, gains | 1-4 per cell at -12..-6 dB | 0 | 0 |
| Receive gain -40 / +10 dB, VOX 200 ms (PING rows) | as in the entry below | 29-30 | identical to 008862aa |
| Tone ACKs (-6, 3, 10 dB, three beds) | 0 | 0 | 0 |

Where the OFDM rate is not lower than base: at -12..-3 dB nominal (-15..-6 dB average in-band; the
frame is peak-normalized). There the LTS pair is below the test's reach (Z grows as the pair product's
SNR, ~gamma^2 per carrier: mean Z < 2 at -6 dB average), the frame after the chirp is noise to every
test, and an OFDM anchor is the same evidence as a PING whose training is buried - 20 of 30 real PINGs at
-12..-6 dB on the 80m bed show no training (probe, 10 per cell). The verdict answers both at its PING
rate; base's lower OFDM counts there are its PING losses (its OFDM and PING rows agree within 1-2).
Requiring a visible training for a PING would cut those OFDM counts and two thirds of the PINGs.
After a PONG on the 80m bed the same holds (-12..-3 dB: 18 19 15 15 -> 28 29 30 28 -> 27 27 26 18,
PINGs answered 18 19 16 17 -> 28 29 30 29 -> 28 28 30 29).

**Verification.** `cmake --build build -j2 && ctest -j2 -E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|
UltraTncSimAudio"`: 130 / 130. Replay corpus (`tools/replay_corpus.sh`, 30 bundles) against 9205ddd8 and
008862aa: IDENTICAL. CTest `ChirpCfar` (+1 check): a +14 dB 500 Hz (1000 ms) chirp entering
band-limited noise past the up search: 41 / 60 windows claimed an up chirp before it at 9205ddd8, 0 / 60
now (a two-sided local reference: 2 / 60); floors, false locks on noise and the real chirps' reach
unchanged. CTest `PingGapSpectral` (75 checks, was 66): the LTS-pair test on noise 1 / 4000 and with a
15-30 dB crash over the pair 1 / 4000 (its share, alpha/3 = 3.3e-4), mean Z 1.01 (Exp(1): 1); every
payload test together 2 / 4000 (design 1e-3); the wideband plan carries the 1024 / 59 / CP 96 grid, the
500 Hz plan none; a PING at 40 dB never runs or trips it over lock timing +-48 samples and CFO errors
+-2.4 Hz (training visible 39 / 39; ungated Z <= 3.9); an OFDM_CHIRP anchor at 0 dB average in-band in a
noise bed that ebbed 3 dB from the silent spans: broadband guard 0 / 200, LTS pair 199 / 200, read as
noise 1 / 200; end to end at receive gains -40 / 0 / +10 dB an OFDM anchor at 6 and 10 dB is not a PING
(the AWGN 0 / 3 dB end-to-end cases were dropped from the CTest: Z there spans 4-24, the statistic-level
ebb case pins the reach). Bench repro of (2): `--bed awgn --narrow --snrs 6,10 --snr-index 6 --trials 30
--frames connect --after-pong`: 0 / 0 early, 30 / 30 decoded (008862aa 4 / 5 early).

---

## 2026-12-05: the PING verdict reads the window after the chirp on its spectrum, symbol by symbol (BUG-PING-CLASSIFIER-CRASH)

**What broke.** GUI gate, 80m QRN bed 3 dB, seed 44: BRAVO heard ALPHA's PINGs at chirp correlation
0.96 and answered neither of the first two (`PING check: ratio=1.585` / `1.461`, then a full decode, no
verdict); the third was PONGed at 60 s and the session failed (125 s). Root cause, at 9205ddd8:
`streaming_frame_policy.hpp:220` (`gap_is_noise`: the window's in-band RMS <= 1.5x `idle_noise_rms`)
fed by `streaming_ofdm_decode.cpp:797` (`idle_noise_rms` = max(inter-chirp gap RMS, idle min-statistics
floor)) and `:840` (`data_inband_rms`, the MEAN over the 5000-sample window). The reference is the
quiet between crashes; a crash in the ~104 ms window - or the noise swelling over the tenths of a
second between the inter-chirp gap and the window - reads as a payload, and with it both the window
verdict (PATH1) and PATH2 after the decode (`payload_energy_absent` = silence || `gap_is_noise`,
`:232`). Measured through ModemEngine on the 80m bed (below): 57-93 % of PINGs answered at every SNR.
The same RMS fed `gap_test_informative` (`:225`, training in-band RMS >= 2.12x the floor): a crash in
the TRAINING read as a strong training (and so did the silence ratio, `:206`), so after a PONG a
CONNECT at -12..-6 dB was called a PING while on the air (80m bed: 1-3 per cell of 20-30 DBPSK, fast
and 16-FSK CONNECTs).

**Fix (INV-PING-SPECTRAL-001).** The noise arm is `ping_gap_spectral::evaluate`
(`src/gui/modem/ping_gap_spectral.hpp`, called by `StreamingDecoder::evaluatePingGapNoise`; every PING
site reads it through `evaluatePingFrame`'s `PingGapNoise`). No absolute level, no noise estimate from
outside the frame:
- **Concentration.** Each of the window's 4 symbols through rectangular correlators at the chirp CFO:
  the profile's DPSK carriers, the whole bins between them (>= 1 bin from both: 35 wideband, 6 at
  500 Hz), and its 16 handshake tones where it carries 16-FSK (`handshake_mfsk::fits`). DPSK: p_k =
  P(Beta(Nc, J) >= a / (a + s)); 16-FSK: Fisher's g (max / sum of the tones), exact null. Both are exact
  under noise whatever that symbol's level, so a crash's level cancels. Fisher's method over the 4
  symbols (chi-square(8)); a payload when either test clears the 1e-3 false-alarm quantile (split).
  A payload a PING could be confused with concentrates there: the DBPSK CONNECT, the fast one-codeword
  CONNECT and DQPSK session frames on the carriers, the 16-FSK CONNECT and session frames on a tone.
- **Excision.** The frame's own silent spans (inter-chirp gap, gap after the down chirp; 10 ms guards;
  read from the ring): a frequency they show occupied (Gamma(6) at 1e-2) leaves both tests - a CW
  signal or birdie on a carrier is not a payload.
- **Broadband guard.** An OFDM frame's anchor (an idle station hearing a session) fills every bin: the
  training span's quietest 5 ms of in-band power, against the louder silent span's median 5 ms, above
  1. No factor: noise does it only by swelling over the whole 192 ms against both spans (2^-37 for
  independent sub-slots). It judges only frames whose training span does not visibly carry the MC-DPSK
  training (the DPSK statistic over all 9 training symbols, same quantile): a visible training makes
  the frame an MC-DPSK frame - its payload is test 1's - and holds the span's level up. Chosen on the
  beds (noise-only, with a PING training, or with an emulated broadband payload): the window against
  the louder span 2.0 % false trips on 80m frames, against the pooled median 2.9 %, quietest against
  quietest 37 %; training span + window 0.5-1.1 % without a training but ~5-7 % under a strong PING
  training in a swell (hence the visibility rule) and blind to a short (210 ms) broadband frame
  that ends inside the window (1-7 % caught at 6 dB; the training span alone: 90-100 %, false trips
  1.6 % / 0.2 % / 0 on 80m / 40m / AWGN).
- **Informative.** The training's symbols, their signal power down 3 dB (`kPingGapInformativeMarginDb`)
  and down by the window's noise rise over the training span's (median noise-bin powers; a quieter
  window is not credited): the mean per-symbol Fisher term over all 9, times the window's 4, clears
  the window's DPSK threshold. Both refinements came from tracing early PINGs on CONNECTs on the 80m
  bed: 4 training symbols are a noisy yardstick, and a swell starting at the window lowered the
  payload's SNR 6 dB under an informative training. (The transmitted training reads 1.5-2.1 dB UNDER
  the DBPSK payload per carrier - the control clip trims its in-phase peaks - so the yardstick is
  conservative there.)
- **Silence (PATH1) made crash-robust too.** The same crashes broke it the other way: a crash in a
  CONNECT's TRAINING, or a swell over it, read the buried payload as a silent window and the CONNECT
  was called a PING while on the air. Its levels are now each span's MEDIAN 5 ms power
  (`frame_policy::medianSubSlotRms`, raw and in-band; equal to the RMS on a steady span), and where the
  spectral reading exists (every state, `evaluatePingDecision`) silence also needs the training
  visible and no concentration in the window.
- Removed: the RMS noise arm (`idle_noise_rms`, `kMinIdleNoiseRMSForPingGap`, `kPingNoiseGapFactor`).
- Policy unchanged: `pingVerdictBeforeDecodeAllowed` (first contact answers a noise-reading window at
  once; after a PONG or the station's own PING - the 2026-12-04 call-collision guard - only a proven
  one), PATH2 after the decode, the 16-FSK signature veto, `bare_chirp_expected_`.

**Measured** (`tools/ping_verdict_bench`: ModemEngine at both ends - `transmitPing` / `transmit(CONNECT)`,
the hardware TX peak 0.5, OTASim's `createChannelModel` with the bed at the gate's in-band SNR and a
7.3 Hz dial offset, a fresh idle ModemEngine fed 20 ms at a time; 30 trials per cell, each at its own
bed offset; "fresh" = no PONG yet, "after PONG" = a loud PING was answered first and bare chirps are
answered again, as StationCore re-arms them 20 s after a PONG; after-PONG trials whose setup PING went
unanswered are not counted - base 4-10 of 30 on the 80m bed, fix 0). Base -> fix, 30 trials per cell
(20 on ITU Good / Poor), in-band SNR -12, -9, -6, -3, 0, 3, 6, 10 dB:

| Cell | Base | Fix |
|---|---|---|
| 80m QRN, PING, fresh | 20 26 21 17 21 21 28 26 | 29 29 28 29 29 30 30 30 |
| 80m QRN, PING, after PONG (of counted) | 18/20 19/27 16/21 17/22 18/26 22 23 20 | 28 29 30 29 30 30 30 30 |
| 80m QRN, after PONG, CONNECTs called PINGs on the air (DBPSK / fast / 16-FSK, -12..-6 dB) | 2 3 3 / 2 3 4 / 1 2 3 | 0 0 0 / 0 0 0 / 0 0 0 |
| 40m power line, PING, fresh | 25 27 28 29 29 30 30 29 | 30 30 29 30 30 30 30 30 |
| 40m power line, after PONG, CONNECTs on the air (-12, -9 dB; DBPSK / fast / 16-FSK) | 1 1 / 1 1 / 1 1 | 0 0 / 0 0 / 0 0 |
| AWGN, PING fresh and after PONG | 30 at every SNR | 30 (one 29) |
| AWGN, CONNECTs on the air after PONG | 0 | 0 |
| 500 Hz, 80m QRN, PING, fresh | 22 20 19 23 23 22 28 30 | 30 30 30 30 29 30 30 30 |
| 500 Hz, 80m QRN, PING, after PONG | 22 17 18 25 23 29 25 26 | 30 30 28 28 30 30 30 30 |
| 500 Hz, power line / AWGN, PING, fresh | 27-30 / 30 | 30 / 30 |
| 500 Hz, after PONG, CONNECTs on the air, -12..3 dB (QRN, power line, AWGN) | 0-1 | 0-1 |
| 500 Hz, after PONG, CONNECTs on the air, 6 / 10 dB (QRN, power line, AWGN) | 0 0 / 0 0 / 0 0 | 1 4 / 0 5 / 4 5 (residual, below) |
| ITU Good / Poor (-6, 0, 5, 15 dB), PING; CONNECTs on the air after PONG | 19-20 of 20; 0 | 19-20 of 20; 0 |
| 80m QRN at receive gain -40 dB, PING fresh (-6, 0, 3, 10 dB) | 20 26 21 17 | 29 30 30 30 |
| 80m QRN at receive gain +10 dB, PING fresh | 30 29 25 20 | 29 30 30 30 |
| 80m QRN, CONNECTs on the air after PONG (-12, -6, 0 dB) at gain -40 dB (DBPSK; 16-FSK) / +10 dB | 2 3 3; 1 2 / 0 | 0; 0 / 0 |
| 80m QRN, VOX sender (first 200 ms lost), PING fresh, wideband / 500 Hz (-6, 0, 3, 10) | 20 26 21 17 / 22 20 23 29 | 29 30 30 30 / 29 30 30 30 |
| OFDM anchor heard idle, called a PING: 80m QRN, 0 / 3 / 6 / 10 dB | 19 13 12 2 | 26 21 15 4 |
| ... 40m power line | 28 19 4 1 | 30 29 8 2 |
| ... AWGN | 30 26 0 0 | 30 13 2 0 |
| Tone ACKs (-6, 3, 10 dB, three beds) | 0 | 0 |

Trade-offs, measured: (1) an OFDM frame's chirp anchor heard by an idle station at a low SNR is called
a PING more often on the beds (its frame is peak-normalized: "3 dB" is ~-3 dB average in-band, where no
level test separates it from a swelling bed); on AWGN fewer at 3 dB, 2 / 30 more at 6 dB. (2) The 500 Hz
residual: after a narrowband PING was answered and bare chirps re-armed, the narrowband chirp
detector false-locks inside a strong 500 Hz CONNECT's payload (chirp correlation 0.16-0.18, CFO -41 /
-22 Hz against a true +7.3 Hz, gap error -7890 / -4207 samples). Its CFO puts the correlators off the
carriers and its "silent" spans hold the payload, so the spectral reading sees noise; base's window
RMS happened to stand over a quiet inter-chirp gap there. Not in the fresh state (500 Hz CONNECTs heard
idle, 3-15 dB: AWGN 0 / 120 both, 80m QRN base 5 early / 120, fix 0), and not in the 20 s after a
station's PONG (`StationCore::kResponderConnectExpectedMs`: the noise arm is off and silence now needs a
visible training). Follow-up: a false lock's CFO is meaningless - test concentration over a CFO scan, or
reject the lock. (Both trade-offs closed by the follow-up entry above: the lock was a noise lock the
detector's floor should have refused, INV-CHIRP-CFAR-001; OFDM anchors get the LTS-pair test.)

**Verification.** CTest `PingGapSpectral` (new, label slow, ~60 s): null false-alarm rate on Gaussian
noise 8 / 4000 and with a 15-30 dB, 5-60 ms crash in the window 6 / 4000 (design 1e-3); verdicts
identical to the bit at -84 / +54 dB; DBPSK at 3 dB per carrier 200 / 200; 16-FSK at 13 dB per symbol
200 / 200 (at 6 dB, the -12 dB floor, 22 / 200: four symbols cannot show it, the full frame is decoded
first); a steady CW 15 dB over the noise on a carrier excised 400 / 400, no PING lost to it; a
broadband payload at +6 dB caught 200 / 200; noise 6 dB up from the training on: a PING with a visible
training still read as noise 200 / 200 (without one the guard trips: the documented residual); the
500 Hz plan (4 carriers, 6 noise bins, no tones, 2 / 2000 false alarms); end to end through ModemEngine
at receive gains -40 / 0 / +10 dB: a PING with a
25 dB, 40 ms crash in its window answered 6 / 6 at 0 / 3 / 6 dB (the bug's case), a DBPSK and a
16-FSK CONNECT at -12 dB after a PONG never called a PING while on the air, an OFDM anchor at 10 dB not
a PING. Updated: `PingDetector` - its two on-air captures were sent at 1024 samples per symbol (192 ms
of training; measured on the recordings) but decoded at 512, so their "window" was the second half of
the training; the RMS arm could not see that weak training, the spectral one does. Each fixture now
decodes at the profile it was sent with, and both captures are answered at the window (no path
required any more: ota_ping_1 by the noise arm, ota_ping_2 by the median-level silence, ratio 0.47).
`StreamingMCDPSK` - a 500 Hz PING at a station that keyed its own PING waited for the CW0 decode at
0 dB because the RMS informativeness could not prove its window empty; the training proves it now
(answered at the window), and where it cannot (-9 / -12 dB) the verdict still waits (3.6 s).
`StreamingFramePolicy` exercises the policy on the new verdict struct, and the silence ratio's crash
robustness and spectral agreement (a 20 ms crash in a CONNECT's training: ratio 1.0, not silent; one
in a PING's window: still silent; a swell over the training span or a concentrated window: not
silent). The bench's harness (`tools/ping_verdict_bench`) caught two artifacts of its own on the way,
fixed before the table: a verdict landing in the frame's silent 50 ms TX tail counted as "early", and
a setup PING answered late (after the CONNECT began) counted against the CONNECT. ctest (all but the four
GUI/TNC-sim tests): 130 / 130. Replay corpus (`tools/replay_corpus.sh`, 30 bundles): IDENTICAL; every bundle's PING / PONG verdict
is reached on the same path in both builds (14 at the window by the noise arm, 16 by silence) - the
corpus's channels (AWGN, ITU Good / Moderate / Poor, a dip, 500 Hz) carry no crashes.

## 2026-12-05: GUI race for the LTS phantom-bound fix (127d0048)

GUI gate, 2 KB, old = ecd3b52e (main) vs new:
- **ITU Poor 15 dB, CFO 7.3 Hz, seeds 42-46:** 233 -> 210 s summed; retransmission timeouts 4 -> 0. Seed 43, the case the bug was found on: 62 -> 44 s.
- **Poor 15 at CFO -23.5 Hz:** 133 -> 135 s.
- **Poor 15 at CFO 0 Hz:** 117 -> 139 s. Every seed made the SAME CFO decisions in both arms (none applied on s42, one refusal on s43, one correction on s44), so the difference is the fading (1 vs 3 failed frames on identical decisions), not the change.
- **Poor 12, CFO 7.3:** 194 -> 196 s (75/58/61 vs 60/55/81).
- **Controls identical:** Moderate 15/20 x 2 seeds, Good 10, AWGN 20.
- **500 Hz Good 10 / Moderate 20:** within spread.
- **A +4 Hz CFO step at 500 Hz fails on BOTH builds:** new BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION. The old 5 Hz LTS rule never rescued it either.

## 2026-12-05: GUI races for the warm-cadence and structure-template fixes (c14d5a84, 9e344875)

GUI gate, --cfo-hz 7.3 on every case, old = 8a19eb9d (main) vs new:
- **Clean channels:** identical. AWGN 20 is 39 / 39 s wideband; 500 Hz AWGN 20 on seeds 42/43/44 is 91/91/92 vs 92/91/92 s. One earlier 109 s run was one 64QAM R3/4 frame lost by chance; it did not repeat.
- **ITU Good 5 dB, 8 KB, seeds 42-44 (the bug's case):** retransmission timeouts 31 -> 20 and 30 -> 18 in two races. Times are within the fading spread: 436 -> 438 s and 450 -> 474 s summed.
- **ITU Poor 15 and the 500 Hz fading cases:** within their run-to-run spread (+-30 % per pair on fading). Two apparent regressions in the first race were traced to a flat fade on the descriptor and to BUG-LTS-CFO-PHANTOM-BOUND-NO-SIGMA, not to these changes.
- **The structure lock at 500 Hz:** chi ~150 against T 54.8 (was ~45 against 30.8).

## 2026-12-05: the LTS residual-CFO correction tests the phantom bound with the residual's own error (BUG-LTS-CFO-PHANTOM-BOUND-NO-SIGMA)

**What broke.** GUI race ITU Poor 15 dB s43, CFO 7.3 Hz (`/tmp/abwr2_*_w_poor15_s43`): the session's
first anchor chirp read 12.05-12.10 Hz - a 4.8 Hz multipath phantom (ITU Poor's two equal paths are
2 ms apart, so a dominant-path switch between the up- and down-chirp moves one correlation peak the
full 96 samples: 96 / (2 x 10 samples/Hz) = 4.8 Hz). One arm's descriptor LTS read r = -4.70 Hz,
corrected it and decoded everything; the other read r = -6.44 Hz (coh 0.85, sigma_r 0.57 Hz), refused
it ("beyond phantom bound"), decoded the descriptor 4.8 Hz off (|LLR| 0.4), lost the group and took an
RTO (+15 s).
**Root cause.** `channel_equalizer_lts.cpp` applied a significant residual only when `|r| < 5 Hz` -
"the uncertified prior's own phantom bound (CP / (2 kappa) = 4.8 Hz) rounded up": a test on |r| alone,
with no allowance for r's own error. On ITU Poor every phantom IS the bound, so a correct LTS reading
lands past 5 Hz whenever its noise points outward by more than 0.2 Hz (25-40 % of such frames at
sigma_r 0.3-0.8 Hz). The literal was also the wideband value on a path the 500 Hz grid shares (its
prior's support is 2.0 Hz).

**Fix.** `lts_cfo::frameCorrection` (`src/ofdm/lts_cfo_update.hpp`) takes the whole decision; the
equalizer has no literal left (it logs sigma_r and the bound on both outcomes).
- B = `phantomBoundHz(prior sigma)` = sqrt(3) x prior sigma = CP / (2 kappa): the SUPPORT of the
  uniform phantom prior whose sigma already sets the gain K (4.8 Hz wideband, 2.0 Hz at 500 Hz).
- Refused only when |r| - t sqrt(sigma_r^2 + sigma_D^2) > B, t = `significanceThreshold(n)`: the
  significance test's own t_(n-1) quantile at the 3-sigma level (3.17 at n = 47; one level). The LTS
  reads the CFO error plus the channel's own frequency over the pair; for a Gaussian Doppler spectrum
  the pair's correlation is exp(-2 pi^2 sigma_D^2 T^2), so that term scatters by sigma_D Hz whatever T.
  sigma_r measures only the spread ACROSS carriers and misses it on a flat fade, where it is common
  to every carrier. sigma_D = 0.5 Hz: the design channel's (ITU Poor, Doppler spread 1 Hz = 2 sigma_D,
  the channel the 2 ms CP is built for; `kDesignDopplerSigmaHz`). A phantom exactly at B is refused
  on 0.135 % of frames (Gaussian; <= ~2.3 % on a flat Rayleigh fade, whose frequency has heavier
  tails). A reading beyond the limit is no phantom (a false pair, an acquisition error, a real step -
  INV-CFO-007) and stays refused: 15 Hz on a flat channel (limit 6.4 Hz), and the BUG-CFO-REVOKE-TO-
  ZERO case (7.29 Hz at chi 36: limit 7.08 Hz). Wideband limit 6.4-7.2 Hz at coh 0.99-0.85 (9.4 Hz
  at coh 0.5); 500 Hz ~3.8 Hz.
- First built without sigma_D (variant "sigma_r only", measured below): the same mechanism the bug
  had - a hard bound in effect - came back wherever the fade is flat: wideband Poor 18 dB r = -5.69 Hz
  at coh 0.97 (sigma_r 0.22 Hz) for a -4.8 Hz error, refused, descriptor lost; 500 Hz Moderate 20 dB
  r = +2.55 Hz at coh 1.00 (sigma_r 0.07 Hz) for a +2.0 Hz error, refused.
- The correction is unchanged: K r. A certified prior is never moved (INV-CFO-006/007/008 untouched).
  Measured and not taken: projecting K r onto [-B, B] (the truth cannot lie outside the support) -
  on the sigma_r-only variant, the 108 ITU Poor phantom runs below, paired: data frames 1288 = 1288,
  descriptors 1592 vs 1593.
- B is not the frame's measured delay spread: one LTS snapshot of a two-path Rayleigh channel reads
  flat whenever one path holds > 3/4 of the power - 59 of 124 ITU Poor 15 dB snapshots read the
  0.11 ms coherence-bandwidth ceiling on a 2 ms channel (measure_ack_fer desc_light, 3 seeds x 40) -
  so a bound from it would be the channel-flatness gate BUG-LTS-CFO-SEED-GATE forbids; the phantom
  was made by a chirp pair possibly seconds older; and tau_rms is not the maximum excess delay.
- Docs and one comment called the 500 Hz OFDM chirp's tracker phantom bound 0.5 Hz: it is 1.0 Hz
  (`chirpMultipathPhantomBoundHz` of a 500 ms sweep); 0.5 Hz is the narrowband MC-DPSK chirp's (1 s).

**Tool.** `measure_ack_fer --session-cfo-hz V`: each trial's decoder holds V as the session's
handshake CFO (`StreamingDecoder::setKnownCFO`: established, uncertified), V = true CFO + a phantom.
Without it a cold frame is acquired by the structure detector, whose CFO is the frame's own LTS-pair
rotation: no existing config exercised the chirp prior (base and fix read the same there).

**Measured** (measure_ack_fer, production geometry, `--cp medium --preroll-ms 200`, QPSK R1/2 session,
3 seeds {11, 23, 43} x 30 trials, prior offset +4.8 and -4.8 Hz pooled = 180 per cell; descriptor =
`desc_light`, data = `data4_full`). Decoded, base / sigma_r-only variant / final:

| | Poor 12 dB | Poor 15 dB | Poor 18 dB |
|---|---|---|---|
| descriptor, CFO 7.3 Hz | 116 / 177 / 177 | 126 / 176 / 178 | 135 / 178 / 180 |
| descriptor, CFO 0 Hz | 113 / 175 / 175 | 129 / 177 / 177 | 130 / 179 / 180 |
| descriptor, CFO -23.5 Hz | 112 / 173 / 173 | 125 / 178 / 178 | 132 / 180 / 180 |
| data frame, CFO 7.3 Hz | 83 / 121 / 121 | 103 / 146 / 146 | 112 / 158 / 160 |
| data frame, CFO 0 Hz | 77 / 119 / 119 | 104 / 147 / 147 | 115 / 158 / 161 |
| data frame, CFO -23.5 Hz | 86 / 131 / 131 | 104 / 146 / 146 | 118 / 162 / 162 |

Pooled over the three CFOs: descriptors 63 / 70 / 74 % -> 97 / 99 / 100 % at 12 / 15 / 18 dB, data
frames 46 / 58 / 64 % -> 69 / 81 / 89 %. The final variant differs from sigma_r-only in 10 of 108
runs, each one trial better. References at Poor 15 dB, CFO 7.3 Hz (90 trials, every arm identical):
no phantom (prior = true CFO) descriptor 89, data 77; cold acquisition 88 / 76. Identical in all
arms, run for run (102 control runs, sync / decode / CRC / pass counts): Moderate 15 / 20 dB with a
+-2.4 Hz prior (its 1 ms phantom) at all three CFOs (descriptor 534 / 540 and 540 / 540, data
507 / 540 and 533 / 540), AWGN 10 dB, and AWGN 20 dB with a 15 Hz prior error (0 / 90 descriptors,
0 / 90 frames: refused, as it must be). The remaining Poor 12 dB descriptor losses are sync failures
and frames whose LTS pair reads the phantom inside its own noise (|r| <= t sigma_r at low
coherence), not bound refusals (DEBUG, 2 seeds x 30: 0 refused).

**500 Hz** (`--waveform narrow`, CFO 7.3 Hz, QPSK R1/2, 3 seeds x 20 = 60 per cell, prior offset
0 / +1 / +2 / -2 / +4 Hz; AWGN 10, Good 10, Moderate 20 dB). B = 2.0 Hz there (the old literal let
the LTS correct up to 5 Hz on this grid). Every cell with |offset| <= 2 Hz is identical run for run
in base and final (the sigma_r-only variant lost Moderate 20 dB +-2 Hz: data 120 -> 109, descriptors
120 -> 115 - the flat-fade Doppler above). A +4 Hz prior error, no phantom of this grid, is now
refused at ~3.8 Hz: descriptors 179 -> 44 of 180, data frames 178 -> 28 of 180 (base corrected it).
That is the intended consequence of deriving the bound - such an error on 500 Hz can only be a
CFO step or a stale reference, which the chirp tracker owns (INV-CFO-007) - and the case to watch.
The wideband limit moved the other way (5 Hz -> 6.4-7.2 Hz): AWGN 20 dB descriptors with a 6 Hz
prior error 0 -> 40 of 40, with 8 Hz 0 and 0 (seeds 11, 23; 11 only at 8 Hz).

**Verification.** CTest `LtsCfoUpdate` §6: B = 4.800 Hz wideband / 2.000 Hz at 500 Hz; r = B +
sigma_r applied (both signs), the GUI's -6.44 Hz at coh 0.85 applied, the two flat-fade readings
(-5.69 Hz wideband, +2.55 Hz at 500 Hz) applied, 4 Hz at 500 Hz refused, B + t sqrt(sigma_r^2 +
sigma_D^2) + 0.01 refused, 15 Hz refused at coh 0.99 and 0.85, a certified prior untouched; Monte
Carlo (20 000 frames, 47 carriers, 0.35 rad): a true phantom AT the bound corrected on 100.00 % (the
hard 5 Hz test: 72.1 %), a true 15 Hz offset on a flat channel never. ctest (all but the four
GUI/TNC-sim tests) 129 / 129 with each variant. Replay corpus (`tools/replay_corpus.sh`, 30
bundles): IDENTICAL for both variants; its two applied LTS corrections (0.67 Hz at 500 Hz,
-2.36 Hz wideband) unchanged.

---

## 2026-12-05: the structure detector's template spans the shortest connected frame on every grid (500 Hz: 9 -> 23 symbols); GUI race regressions analysed

**Context.** GUI race of the light-search fix (c14d5a84) vs 8a19eb9d: Good 5 dB 8 KB RTOs 0/12/19 ->
0/4/16; two cases slower: 500 Hz Good 10 s42 (130 -> 163 s, 0 -> 1 RTO) and Poor 15 s43 (46 -> 61 s,
0 -> 1 RTO). Neither was caused by c14d5a84; the first exposed a 500 Hz detector defect, fixed here.

**500 Hz Good 10 s42.** No `warm cadence spent` in the run: the change never acted. After group 4
(81.2 s) both binaries armed the group-start search (`noteGroupDelivered`) and ran the 500 Hz structure
detector from 83 s (`min=33000`: the 500 Hz structure window, not the 120 000-sample chirp search).
The next burst's descriptor sat in a flat fade (RX rms 0.041 at 83 s against noise 0.038) and was
missed by both; its two data frames could only be found by the DATA template. The old arm locked
frame 2 at chi 32.1 against T = 30.8 and survived; the new arm locked neither, and the sender timed
out at 105.5 s. **Root cause:** the template was 9 symbols on every grid - the wideband one-codeword
control frame's length, a wideband constant on a shared path. On 21 carriers the data template held
~33 known cells against T = 30.8 (K = 7): a data frame was found only at per-cell coherence >= 0.96
(observed member locks: chi 32-33 at rho 0.96-0.98). Measured (scratch harness, `detectFrameStructure`
on real frames, per-cell SNR, 24-30 trials per point):

| 500 Hz, P(found in one window) | AWGN 4 dB | AWGN 8 dB | Good 6 / 10 dB | Moderate 6 / 10 dB | Poor 6 / 10 dB |
|---|---|---|---|---|---|
| data frame QPSK R2/3, 9 symbols | 0.00 | 0.25 | 0.29 / 0.38 | 0.08 / 0.29 | 0.00 / 0.04 |
| data frame QPSK R2/3, 23 symbols | 1.00 | 1.00 | 0.71 / 0.75 | 0.50 / 0.67 | 0.42 / 0.42 |
| descriptor QPSK R1/4, 9 symbols | 0.75 | 1.00 | 0.58 / 0.75 | 0.38 / 0.54 | 0.21 / 0.29 |
| descriptor QPSK R1/4, 23 symbols | 1.00 | 1.00 | 0.83 / 0.92 | 0.67 / 0.92 | 0.67 / 0.71 |

For reference the wideband detector finds a data frame at 0 dB (0.60) and 2 dB (1.00) per cell; a
500 Hz QPSK R2/3 frame decodes at ~4-5 dB. So the structure detector CAN serve 21 carriers - with the
template of its own grid; no light-scan special case is needed.
**Fix.** `structureTemplateSymbols(config, Ls)` (`ofdm_chirp_waveform.cpp`): LTS1, LTS2 and the data
symbols of the shortest frame a connected session sends, the one-codeword control frame at the control
profile (`minSamplesForCWCountExplicit(1, QPSK, carriers, pilots, R1/4 grid)`): 9 on the wideband grid
(unchanged), 23 on 500 Hz (= the 51 520-sample descriptor). Lag groups 2..S-1 (K = S - 2), the Gamma(K)
threshold, `frameStructureSpanSamples` and so the search window follow (500 Hz: 33 000 -> 64 360
samples; ~0.25 s more lock latency, and a descriptor has to be whole before it decodes anyway).
**Also fixed (BUG-STRUCTURE-TEMPLATE-CACHE-GEOMETRY):** the per-thread template cache was keyed by
pilot spacing only. The control grid's spacing is the same on both grids, so a decode thread that
served a wideband session and then a 500 Hz one reused the 59-carrier template on the 21-carrier grid:
carrier indices up to 58 into 21-element symbol vectors (out-of-range reads), and the reverse gave a
wrong statistic. The key now holds FFT size, carrier count, pilot spacing and template length; the
threshold cache holds K.

**Poor 15 s43.** The arms diverged at the session's first, chirp-anchored descriptor (21.29 s), before
any light pass. Both read the dual chirp at 12.05-12.10 Hz (true 7.3 Hz: a 4.8 Hz multipath phantom, the
ITU Poor bound). The old arm's LTS residual read -4.70 Hz and was applied (12.05 -> 7.66 Hz, certified
6.24 Hz); the new arm's read -6.44 Hz (coh 0.85) and was refused ("beyond phantom bound": the hard
`|r| < 5 Hz` test in `channel_equalizer_lts.cpp`, no allowance for the residual's own sigma ~0.7 Hz). The
descriptor decoded at 12.1 Hz with |LLR| 0.4 and failed, frames 1-2 failed, frame 3 decoded through the
full-anchor DATA fallback; BRAVO's ACK (mask 0x0004, group 63 - no descriptor) went out at the 12 ms
tone rung and ALPHA never detected it: RTO at 37.1 s. Logged as BUG-LTS-CFO-PHANTOM-BOUND-NO-SIGMA
(open). The cadence did act once (26.5 s, after frame 4 failed its LLR pre-gate); the structure search
then found frame 5 (rho 0.65), which failed 0/8 - the light scan could not have done better.

**Verification.** Replay corpus vs c14d5a84: 29 of 30 bundles identical (every wideband bundle: the
wideband template is unchanged). nb_awgn0 BRAVO decodes the same frames; one group is labelled 1
instead of 2: the larger window locks that burst's FULL-anchor descriptor ~0.25 s later, the replay
applies the recorded data-mode change (live: 11 ms after that descriptor's decode, it follows from it) at
its live time first, and the reconfig's cursor reset skips the descriptor; the structure detector then
finds the marked group head itself (chi 73.6, T 54.8) and the group decodes 2/2 without its
descriptor's seq. A replay-ordering artifact: live the data-mode change follows the decoder's own
descriptor decode. CTest `FrameStructureDetector` §9: the template spans the control frame on both
grids; a 500 Hz data frame at 4 dB per cell found 16/16 (0/20 with 9 symbols), a descriptor at 2 dB
16/16; no false alarm on 30 noise-only 500 Hz windows. Full CTest passes.

## 2026-12-05: the light LTS searches only where the warm cadence predicts a frame; every other connected pass is the group-start search (BUG-WARM-HANDOFF-LIGHT-SEARCH-GRINDS)

**Broken.** A connected OFDM receiver whose next frame was not where the warm cadence predicted kept
searching with LIGHT-LTS windows (9 600 samples, 100 ms steps, thresholds 0.90 for QPSK/BPSK and 0.52
otherwise, relaxed at reject streaks 5/8) and armed the frame-structure group-start search only after
12 rejects (`kConnectedOFDMReanchorEscalateStreak`): ~1.2 s of audio scanned at unknown positions by a
detector with no false-alarm budget, long enough to pass the next turn's descriptor (GUI ITU Good 5 dB
seed 42, 8 KB: 8 escalations, 8 retransmission timeouts; 119 of 122 rejects at correlation 0.16-0.17).
**Root cause.** The light-LTS detector had two jobs: the warm cadence window (the frame contiguous with
the last one decoded - a kept descriptor's group head, the next frame of a turn decoded frame by frame -
at a known position, +-20 ms, with the WARM position gate), and a scan of unknown positions once that
prediction was spent - the group-start detector's job since R15. In the replay corpus every grind
started the same way: a DATA frame decoded on the per-frame path (a structure lock on a member after a
lost descriptor, or a turn's last frame), a cadence prediction of a contiguous frame that was not on
the air, its position-gated decode failing, then the scan. Every warm DESCRIPTOR hand-off in the corpus
found or position-gated its group head in the cadence window (the hand-off itself was right).
**Changed.**
- `frame_arrival_policy::cadenceWindowDue(plan, misses)` (new, pure): the cadence window is due when the
  warm plan is active or waiting for its samples and no prediction has missed since the last decoded
  frame.
- `SyncController::acquireSearchWindow`: a light pass with no due cadence window arms the group-start
  search (`expect_full_ofdm_anchor_`, reject streak cleared, log `warm cadence spent (...): group-start
  search`) and returns no window; the next pass runs the group-start search (the frame-structure
  detector; the dual chirp for a handshake-less receiver or during handshake confirmation) - the
  transition the 12-reject escalation made, without the scan. The decision is taken under the ring
  lock, atomically with the plan (no change to lock discipline).
- Deleted: the 12-reject escalation in `SyncController::detectConnectedLightSync` (unreachable: one
  light pass per prediction) with `signal_policy::kConnectedOFDMReanchorEscalateStreak`;
  `detectConnectedLightSync` loses its unused `mode` argument.
- Unchanged: the warm descriptor hand-off (`keepDescriptorWarmHandoff`), its narrow window and the WARM
  position gate; the descriptor decode and its known-bits retry (INV-DESC-*); the structure detector.
- CTest `StreamingConfig` (control-only teardown retires a stale DATA wait): its truncated DATA
  candidate is now found by the structure search (no warm prediction there), so the fixture supplies
  one structure window of audio past the first search step (still far short of the 12-CW body, a new
  check pins that); the other checks are unchanged.
- `tools/replay_corpus.sh --compare` compared nothing after the first DIFF bundle (`set -e` +
  `pipefail` on `diff | sed`); it now compares every bundle.
- KNOWN_BUGS: an empty "(open)" heading of BUG-STRUCTURE-LOCK-STALE-GROUP-WAIT (fixed 2026-12-04,
  c001ebea; the heading was re-added by e81adb89) removed; BUG-LIGHT-SYNC-THRESHOLD-BY-MODULATION's
  remaining scope noted.

**Verification - replay corpus** (`tools/replay_corpus.sh`, 15 cases / 30 bundles, base 8a19eb9d vs this
change; the 15 ALPHA bundles and 13 of 15 BRAVO bundles decode IDENTICALLY, every MC-DPSK, 500 Hz and
clean wideband case among them). BRAVO, base -> new:

| Bundle | frames (non-group) | groups complete / seen | members ok / failed | light-LTS rejects | 12-reject escalations | cadence spent | fingerprint |
|---|---|---|---|---|---|---|---|
| mc_awgn-5, mc_good-3_cfo7 | 25, 25 | - | - | 0 | 0 | 0 | SAME |
| nb_awgn0 / nb_awgn20_cfo7 / nb_good10 / nb_moderate20 | 2 / 3 / 2 / 2 | 5/5, 3/3, 4/4, 3/3 | 10/0, 6/0, 8/0, 6/0 | 0 | 0 | 0 | SAME |
| wb_awgn20_cfo7 | 2 | 2/2 | 8/0 | 0 | 0 | 0 | SAME |
| wb_awgn3 | 5 | 4/5 | 30/4 | 0 | 0 | 0 | SAME |
| wb_moderate15 | 2 | 2/2 | 8/0 | 0 | 0 | 0 | SAME |
| wb_good5 | 2 | 3/5 | 20/10 | 0 | 0 | 0 | SAME |
| wb_dip0 | 4 | 3/3 | 13/0 | 8 -> 0 | 0 | 1 | SAME |
| wb_good10_cfo7 | 4 | 2/3 | 13/3 | 12 -> 0 | 1 -> 0 | 1 | SAME |
| wb_good20_cfo7 | 4 | 2/3 | 11/1 | 12 -> 0 | 1 -> 0 | 1 | SAME |
| wb_poor15 | 4 -> **5** | 1/1 | 5/0 | 12 -> 0 | 1 -> 0 | 2 | DIFF |
| wb_good5_s44_misses | 5 | 7/13 -> **8/14** | 53/18 -> **56/18** | 12 -> 0 | 1 -> 0 | 1 | DIFF |

- wb_dip0, wb_good10_cfo7, wb_good20_cfo7: after the session's last DATA frame the next frame was the
  peer's DISCONNECT; both builds decode it, the new one through the structure detector right after the
  cadence miss (wb_good20: at the same 45.7 s), without the 8-12 rejected windows.
- wb_poor15: after the turn's last frame the scan never acquired the peer's next frame, a 230-byte
  DATA (seq 7); its best candidate, 0.2 s ahead of that frame's training, read 0.74 under QPSK's 0.90
  bar. The structure detector acquires the frame (rho 0.80) and it decodes.
- wb_good5_s44_misses: after the last frame of a group decoded frame by frame (its descriptor lost), the
  scan rejected 12 windows at 155.3-158.8 s of audio and passed the next turn's descriptor; nothing
  more was acquired until the sender's retransmission at 171 s. The structure detector finds that
  descriptor at 155.7 s
  (rho 0.80), the warm hand-off position-gates the group head, and the 3-frame group (seq 42, 43, 49)
  decodes - live, that is the ACK that saves the retransmission timeout (the replay follows the
  recorded protocol, so the resend still arrives and decodes as before).

**Tests.** CTest `SyncControllerPhase` gains `test_light_search_only_on_a_due_cadence_window`: a due
window (just-decoded frame, cursor at its end) gets the narrow warm window and leaves the group-start
search off; a missed prediction, a prediction behind or ahead of the cursor, and no prediction each arm
it and get no light window; an already armed controller still serves a light request. Full CTest
(minus the GUI/TNC/OTASim real-time suites) passes; build clean, no new warnings.

## 2026-12-05: BUG-MI-RATE-FAST-FADING-OPTIMISTIC closed by measurement (no change); measure_ack_fer logs within-frame motion

- `measure_ack_fer --frame-log` G lines gain a final `tcv` column: the frame's within-frame channel
  motion (power-weighted temporal CV^2 of its pilot magnitudes, -1 unmeasured); the earlier columns
  are unchanged.
- The hypothesis that the per-carrier effective SNR reads optimistic because the channel moves inside a
  frame was tested on 935 burst groups (16QAM R2/3 and QPSK R1/2 at their waterfalls, AWGN / Good /
  Moderate / Poor): 16QAM residuals are within +-0.02 on every channel and its optimism is largest at
  the LOWEST within-frame motion. No time-sliced effective SNR: the bug is closed (KNOWN_BUGS has the
  table).

## 2026-12-05: comments describe the code as it is (history lives in this log, KNOWN_BUGS and git)

**Why:** six months of iteration left the code comments reading like a diary: "until <date> this
was ...", dated A/B logs, descriptions of deleted mechanisms and env knobs, implementation-plan step
labels ("§15 step 4d-iii", "Phase 1", "fix 4"), refactor tags ("§7 C3 Phase 2"), and AI-review
references. Some had drifted into statements that are false about the current code.

**Changed (comment-only, 94 files under `src/` and `include/`, +1299 / -1569 lines):** every dated
note in a comment is gone (129 dates -> 0) and every "§N step" plan label (35 -> 0); old-behaviour
narrative, deleted-knob/mechanism notes and duplicate explanations removed; measured numbers that
justify a constant still in the code kept, in the present tense; one short BUG-/INV- ID kept where it
explains a guard. Largest: `protocol/connection_rate.cpp`, `latent_rate_controller.hpp`,
`gui/modem/streaming_decoder.hpp`, `modem_engine.cpp`, `waveform_selection.hpp`, `connection_arq.cpp`,
`streaming_ofdm_decode.cpp`, `connection_handlers.cpp`, `connection.hpp`,
`streaming_sync_acquisition.cpp`, `frame_v2.hpp`, `ofdm/symbol_timing_contract.hpp`. Three comment
blocks that sat above the wrong declaration were moved (`Connection::noteDataBurstKeydown`,
`StreamingDecoder::burst_transport_rx_`, the DESC-SWITCH binding in `modem_protocol_binding.hpp`).
Names of other products and technique sources left the comments (the TNC's host-interface protocol
name stays where it names the interface the TNC implements). No code, string literal (log text
included), preprocessor line or license header changed.

**Comments that were wrong about the current code, now corrected** (selection): env knobs no code
reads (`ULTRA_WARM_TURNAROUND`, `ULTRA_EVM_DEMOTE`, `ULTRA_LATENT_RATE`, `ULTRA_RX_RATE_CMD`,
`ULTRA_S16_WARM_HANDOFF`, `ULTRA_CHEST_NOISE_SCALE`, `ULTRA_R12/R23/R34_PILOT_SPACING`,
`ULTRA_WIENER_SMOOTHING`, `ULTRA_WIENER_DOPPLER_EST`); the tone-ACK monitor's config comment (25 ms
only, 90k buffer, `// 172,800`: it scans the 5-rung staircase to 200 ms, buffer 336,000); the tone-ACK
CFO search range (+-50 -> +-100 Hz); the Good Wiener override (0.5 -> 1 ms; the log string still says
0.5 ms) and the coherence-area thresholds (0.20/0.12 -> the constants' 0.05/0.00); the decoder ring
(10 s -> 50 s); `CORR_NOISE_THRESHOLD` (described as a gate, only a diagnostic EMA); narrowband OFDM
described as a fixed-rate session (it climbs); `steady_delivery` described as the sender's own clean
streak (it is the peer's ACK); the MODE_CHANGE dedup state described as not cleared at
enterConnected/enterDisconnected (it is); "knob-gated" descriptor mode hop and retx pacing (no knob);
decision-directed tracker consumers that no longer exist (`soft_demap.hpp`, equalizer comments,
`symbol_timing_contract.hpp`); a duplicate MODE_CHANGE "3-copy ACK set" (one ACK); OFDM_CHIRP "DQPSK"
data and a "DQPSK R1/4" control profile (coherent QPSK..64QAM; QPSK R1/4); the OFDM type defaults
(512-FFT geometry, rate-based pilot placement); about 20 stale `file:line` references now name the
function instead.

**Proof the compiled code is unchanged:** Release build before and after; for every object file
(650) `otool -t` (`__TEXT,__text`) plus `__TEXT,__cstring`, `__TEXT,__const`, `__DATA,__data` and
`__DATA,__const` dumped to one file per object and compared: 644 of 650 identical as built, and the six
that embed build provenance (`diagnostics_recorder.cpp`, `app.cpp`, `main_gui.cpp`, `ultra_replay`,
`ultra_report`, `ultra_tnc`) differ only by `kBuildDirty` (the edited tree builds as "dirty":
`"true"`/`"false"` string lengths); recompiled with the generated `build_info.hpp` pinned to the
baseline's `kBuildDirty = false`, all 650 are byte-identical. `__LINE__` reaches object
code only through `assert` in sources compiled into tests with `-UNDEBUG`
(`fec/ldpc_802_11n.hpp:181,240`, `streaming_ofdm_decode.cpp:753`, `tone_burst_payload.cpp:397`): the
first and last files are untouched and `streaming_ofdm_decode.cpp`'s edits above line 753 keep its line
count, so no immediate moves. A comment-stripped token comparison of all 94 files against HEAD
matches. `ctest -E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`: 129/129 passed.
Replay corpus (`tools/replay_corpus.sh -j 1`, before vs after `--compare`): IDENTICAL, all 30 bundles.
`docs/MODEM_INFRASTRUCTURE_MAP.md`: 75 `file:line` references into touched files shifted to the new
line numbers.

---

## 2026-12-05: third dead-code round (pilot CFO tracker, ConnectFrame DISCONNECT receive path, GROUP_ACK/NACK, forced CW plumbing); CFO measured is a flag

**Why:** the CFO-flow / protocol-spec doc pass and R24 (entries below) found code no path reaches:
the per-symbol pilot CFO tracker behind `constexpr bool enable_pilot_cfo_tracking = false` (disabled
since 2026-02-09), a header nothing includes, a receive path for a frame no sender emits, two frame
types with no sender, a config field with no production writer, two ACK-timeout floors for a symbol
length no rung uses, and test-only accessors on production classes. Two small real fixes rode along:
the 500 Hz ARQ window could pass the tone ACK's 16-bit frame mask on a forced frame size, and
`OFDMChirpWaveform::estimatedCFO` decided "measured" by `|cfo| > 0.1 Hz`.

**Changed:**
- Pilot CFO tracker deleted (`updateChannelEstimate`, `channel_equalizer_pilot.cpp`) with what only it
  used: `OFDMDemodulator::Impl::freq_offset_filtered` (written in five places, read only by the
  tracker), `symbols_since_sync`, `pilot_phase_correction` (never read), `FREQ_OFFSET_ALPHA`,
  `CFO_ACQUISITION_SYMBOLS`, `MAX_CFO_HZ`. Kept: the CPE correction and the CPE trajectory
  (`cpe_cfo.hpp`, the frame CFO measurement), `prev_pilot_phases` (the temporal noise comparison).
- `src/sim/hf_channel.hpp` deleted (aliases of `ota_channel_core` models; no include, no CMake entry).
- ConnectFrame-form DISCONNECT receive side deleted: `Connection::handleDisconnectFrame` and its
  fallback in `onFrameReceived`, DISCONNECT in `v2::isConnectFrame`, `ProtocolEngine`'s 44-byte legacy
  DISCONNECT framing. No sender since bc102c4e, and the byte-stream path could not reach it anyway
  (`parseHeader` checks a DISCONNECT header as a 20-byte control frame). The ControlFrame DISCONNECT
  path and the wire value 0x15 are unchanged.
- GROUP_ACK / GROUP_NACK removed: the `FrameType` entries (0x26 / 0x27 reserved, a comment like 0x34),
  `isControlFrame` membership, `ControlFrame::makeGroupAck`, `getGroupAckSeq` / `getGroupAckQuality` /
  `getGroupNackSeq`, `ModemEngine::transmit`'s full-anchor turn-token classification of both, and the
  never-read `Connection::pending_ack_quality_q_`. Comments that still described an OFDM GROUP_ACK
  sent beside the tone ACK corrected. The whitening test and FrameV2's "no mode in a control payload"
  check use the SACK production sends (`makeNack` retyped to ACK).
- `ConnectionConfig::forced_cw_count` deleted: no production writer (GUI and TNC construct the default
  config). With it the CONNECT `cw_count` argument (this code now always sends 0 = AUTO; the responder
  still honours a nonzero value), the forced branch of the five rate-change / probe CW picks, and
  `receiverRateCommandCandidateCWCount`'s override parameter. `ULTRA_FRAME_CW` is its own connect-time
  path (`handleConnect`, `handleConnectAck`, `acceptCall`) and is untouched. Tests moved: the
  255-byte tiny-capacity message case runs on `ULTRA_FRAME_CW=1` and reads the negotiated CW from the
  data-mode callback; the startup-probe "operator-forced 16-codeword frame" case is deleted (no
  production path builds that geometry now); ConnectionPolicy's "explicit forced-CW override" check is
  deleted with the parameter.
- MC-DPSK DBPSK `sps >= 2048` ACK-timeout floors (`configureArqForCurrentDataMode`, scalar and table)
  and `kMCDPSKRobustLowAckTimeoutFloorMs` deleted: every MC-DPSK rung is sps 1024 and none is DBPSK.
- Test-only accessors: `Connection::robustControlModulationForTest` moved into test_waveform_follow's
  `ConnectionAdaptiveTestAccess`; `Connection::getForcedFrameCodewords` /
  `ProtocolEngine::getForcedFrameCodewords` deleted.
- **Behaviour change (forced path only):** `narrowOFDMArqWindowFrames(cw)` = min(2 bursts,
  `kToneBurstAckWindowCapFrames`). At a forced 1-codeword 500 Hz frame (`ULTRA_FRAME_CW=1`) a burst is
  16 frames and the window was 32, half of it outside the tone ACK's 16-bit frame mask (un-ACKable,
  resent forever); it is now 16 (one burst). Every other frame size is unchanged (2 cw: 16; 8 cw: 4).
  A `static_assert` checks every frame size 1..16 (window <= mask, window >= burst), like the wideband
  windows' assert; ConnectionPolicy checks it at run time too.
- `OFDMChirpWaveform::estimatedCFO` returns `last_cfo_` when `has_last_cfo_` is set (beside each of
  the four `last_cfo_` writes: chirp sync, structure sync, warm-LTS sync, `process()`), not when
  `|last_cfo_| > 0.1` (the project rule: "CFO measured" is a flag, BUG-PEER-CFO-ZERO-SENTINEL). Like
  `last_cfo_`, the flag is never cleared (the CFO is kept across `reset()`).

**Verified:**
- Build clean, no new warnings (only the existing linker / third-party ones).
- `ctest --test-dir build -j2 -E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`:
  129/129 passed.
- Replay corpus (30 bundles) `--compare` against 6f74441b: IDENTICAL.
- `estimatedCFO` neutrality, measured: a temporary build computed the old (`|last_cfo_| > 0.1`) and
  new (flag) choice at every call and logged any difference. Replay corpus: 233 calls took the
  branch where the two can differ (a measurement with |CFO| <= 0.1 Hz, 192 of them exactly
  0 Hz: the 0 Hz-dial cases), 0 differences; CTest: 971 (818 at exactly 0 Hz) such calls, 0 differences. Why: the
  callers read `estimatedCFO` after a demodulated frame, and `process()` sets `last_cfo_` to the
  demodulator's value, so the two sources agree there.

## 2026-12-05: CFO flow, protocol spec, build system and quality docs brought in line with the code (docs only)

**Broken:** the reference audit of CLAUDE.md / INVARIANTS.md / the map (entry below) listed five more
docs that still named deleted code and described behaviour the code no longer has (map §8).
`docs/CFO_CORRECTION_FLOW.md` is the CFO architecture doc CLAUDE.md marks CRITICAL.

**Changed (docs only, no code):**
- `docs/CFO_CORRECTION_FLOW.md`: describes the chain as it is - the dual chirp
  (`ChirpSync::detectDualChirp`, the only chirp detector; the single-chirp API went 2026-12-05) with
  the +-100 / +-50 Hz acquisition range (INV-CFO-008); a new section on `sync::CFOTracker` (drift
  clamp, clamp reference = chirp median until certified, connected full-anchor warm keep, CFO step
  INV-CFO-007 incl. `adoptDecodedStep` and the sender's tone-ACK re-centre, session reference,
  certification / rollback / revoke by burst outcome, the control-frame CPE certificate); the LTS
  stage with its file (`channel_equalizer_lts.cpp`) and how the prior's state reaches it
  (`setCfoPriorCertified` per frame); Stage 3 says the per-symbol pilot CFO tracker has been
  DISABLED since 2026-02-09 (`enable_pilot_cfo_tracking = false`): per symbol only the CPE
  correction runs, and its trajectory gives the frame CFO measurement (`cpe_cfo.hpp`); the feedback
  loop is `CFOTracker::ingestPilotCfo` at every OFDM decode site (with its +-2 Hz clamp rules), not
  `last_cfo_.store`; the "StreamingDecoder CFO Drift Limiting" block (`MAX_CFO_DRIFT_HZ`,
  `|known| > 0.01`) and the DQPSK-reference section replaced by short dated notes; the
  `cli_simulator --tx-cfo` stage replaced by the GUI gate's `--cfo-hz/--cfo-profile/--cfo-step`
  (OTASim `FrequencyShiftChannelModel`) and `measure_ack_fer --cfo-hz`; files table rebuilt
  (no `demodulator.cpp` / `channel_equalizer.cpp` / `cli_simulator` / `verify_cfo_chain*`);
  failure-mode rows: the fixed 0.3 Hz threshold and the DQPSK CW-imbalance row marked obsolete, a
  CFO-step row added; invariants 11-12 (acquisition range, step). The 2026-02 status and numbers
  stay, labelled as measured on `cli_simulator` with differential OFDM.
- `docs/PROTOCOL_V2.md`: 0x00 / capability 0x01 reserved (OFDM_COX), `PHY_MASK_V1` 0x80, `ALL` =
  0x70 (not 0x71); 36-byte ConnectFrame with `tx_release_10ms`, the one-codeword fast / 16-FSK
  handshake frames; control types TURNOVER..GROUP_NACK listed (GROUP_ACK / GROUP_NACK have no
  sender); DISCONNECT is a 20-byte ControlFrame (the ConnectFrame form is receive-only legacy);
  flags (bits 6-7 the move epoch, `PHYSICAL_BURST_END`, `EPOCH_REBASE`, `CONNECT_FORCED_PROFILE`; the
  rate-marker bits never existed); responder confirmation has no timer (240 s half-open release);
  OFDM control frames QPSK R1/4; OFDM DATA one turbo codeword; MC-DPSK frame kinds; whitening and
  window-anchor switches gone; ARQ per waveform from `configureArqForCurrentDataMode` (MC-DPSK
  timing-derived 1-3, `kMcDpskMaxWindow`; OFDM 16 at coherent >= R2/3 else 8, `ofdmWindowSize`;
  500 Hz two bursts); SACK layout (bitmap bits 0-15 + epoch 16-17, tone-burst ACK); forced profiles
  (`committedModulationFor`: a modulation the OFDM band cannot carry is committed as QPSK at both
  ends); disconnect retry / grace timing derived per waveform; file payload types and the 16 MiB
  limit.
- `docs/BUILD_SYSTEM.md`: options `ULTRA_USE_LIBHAMLIB` / `ULTRA_FETCH_GRPC`; gRPC/protobuf and
  Hamlib dependencies; every library and executable target; `ultra_core`'s real source list (sync
  and the modem engine come from the shared source lists); deleted headers (`src/psk/dpsk.hpp`,
  `gui/modem/waveform_state.hpp`, `protocol/traffic_profile.hpp`, `protocol/file_stream_header.hpp`,
  `protocol/arq*.hpp`, the codec registry); hardware smoke removed (2026-05-30); CTest list changes
  (EvmRateSelectorClipped added, TrafficProfile / StopWaitARQ deleted); `test_waveform_simple` out of
  the dependency graph.
- `docs/QUALITY_AUDIT.md` and `docs/COVERAGE_MAP.md`: rows naming deleted or split code and tests
  corrected or marked in place (`channel_equalizer.cpp` / `demodulator.cpp` split,
  `streaming_signal_policy.hpp` -> `sync/signal_policy.hpp`, single-carrier DPSK, StopAndWaitARQ,
  CodecFactory registry, multi-codeword OFDM LDPC decode, `LegacyFrameBuilder`, `src/modem/modem.cpp`,
  `cli_simulator`, `agents/`, the hardware smoke; the release-gate channel row now names OTASim's
  `ota_channel_core`). Coverage percentages are the 2026-04-30 measurement, not re-measured.
- Six historical design docs keep their text and get a dated note naming what is gone:
  RETX_PACING_DESIGN_2026_07_03, GROUP_SIZE_LEVER_2026_07_07, PHY_ADAPTATION_DESIGN_2026_05_26,
  SYNC_ACQUISITION_FIX_PLAN_2026_05_31, LDPC_Z_DERIVATION_DESIGN_2026_05_30, PERFORMANCE_HISTORY.
- MODEM_INFRASTRUCTURE_MAP §8: the stale-doc list closed; stale code comments found on the way
  listed there (not fixed here: docs-only change).

**Found in the code (not changed here):** `src/sim/hf_channel.hpp` is included by nothing (aliases of
`ota_channel_core` models); the receiver still parses a ConnectFrame-form DISCONNECT
(`Connection::handleDisconnectFrame`) that no sender emits; GROUP_ACK / GROUP_NACK have no sender;
`OFDMDemodulator::Impl::estimateCFOFromTraining` cannot be reached from `OFDMChirpWaveform::process`
(it always sets the CFO first); the disabled pilot CFO tracker's code still sits behind its constant.

**Verified:** every identifier, file, test name and number written was checked against the tree at
1e3ae200 (grep / read); no build needed (docs only).

## 2026-12-05: one hard-decision rule for every constellation (the transmitter's nearest point)

- `OFDMDemodulator::Impl::hardDecision` was a hand-written slicer per constellation (QPSK, 8PSK, 16QAM,
  32QAM, 64QAM) with rounded level constants (0.7071, 0.3162/0.9487, 0.1543). It is now
  `ofdm_constellation::nearestPoint`: the Euclidean nearest point of the transmitter's own constellation
  (`ofdm_constellation::points(mod)`, `mapBits` over every label, built once per modulation). Every
  slicer was already a nearest-point decision (square QAM per axis, 32QAM's 4x8 rectangle, 8PSK by
  octant), so only the level constants change, by ~1e-5. It is used by the EVM sums and the
  measured-noise LLR residual.
- Verified: ctest 129/129; replay corpus IDENTICAL against 2f315775.

## 2026-12-05: connection_policy.hpp and multi_carrier_dpsk.hpp split into themed headers (pure move)

**Why:** `src/protocol/connection_policy.hpp` (2673 lines) and `src/psk/multi_carrier_dpsk.hpp`
(2406 lines) were the two largest headers in the tree, each mixing several unrelated subjects. No
behaviour change: code and comments moved verbatim; the only new text is a one-line comment at the
top of each new file.

**Changed:**
- `connection_policy.hpp` is an umbrella that includes eight themed headers, in dependency order
  (namespace `ultra::protocol::connection_policy` unchanged, no call site touched):
  - `connection_policy_channel.hpp` (119 lines): fading-index channel class (`classifyChannel`,
    `fadingLabel`), ITU design Doppler, coherence time, the coherence-adjusted fading index,
    `isNearAwgnOFDM`.
  - `connection_policy_timing.hpp` (570): PHY geometry constants (wideband / 500 Hz OFDM, MC-DPSK
    preambles), frame and burst airtime (`wideOFDMFrameTiming`, `wideOFDMWireBurstSamples`,
    `narrowOFDMFrameTiming`, `mcDpskFrameTiming`), the burst frame budget and airtime ceiling, the
    CW-count policy (`recommendCWCount*`), `sessionDataRateBps`.
  - `connection_policy_tx.hpp` (179): TX lead-in / tail guards and their sample arithmetic,
    `ownTxReleaseMs`, the software ALC.
  - `connection_policy_arq.hpp` (599): ARQ windows (`ofdmWindowSize`, `narrowOFDMArqWindowFrames`,
    `mcDpskWindowSizeForTiming`, the tone-ACK mask cap), ACK timeouts and SACK holds (wideband,
    unified burst, 500 Hz, MC-DPSK), listen-before-ACK, the anchored-burst backstop, retransmission
    trough pacing, the singleton-descriptor resend rules.
  - `connection_policy_rungs.hpp` (313): MC-DPSK rungs and up-step margins, the tone ACK's session
    rung words, `McDpskRateController` and probe pacing, `mcDpskRungBelow`, the 500 Hz rung commands
    (`flatFadingRungCommand`, `narrowRungCap`, steadiness bounds).
  - `connection_policy_follow.hpp` (160): `UpCrossingGate` and the down-crossing's ski-rental timing.
  - `connection_policy_connect_snr.hpp` (525): reading scales (`kOfdmLegacyAnchorScaleOffsetDb`,
    `kMcDpskReadingBelowChannelDb`), `ConnectSnrPool`, the stale wire sentinel, the selection SNR
    basis (`dialEquivalentSnrDb`, `connectSelectionSnrDb`).
  - `connection_policy_selection.hpp` (357): `LadderRung` / `ladderRungForId`, the ladder pick
    (`selectLadderRung`, `mcDpskLadderRung`, `selectLadderRungPaprCorrected`), mode negotiation,
    `committedModulationFor`, the scripted-disconnect grace.
- `multi_carrier_dpsk.hpp` keeps its file comment and includes:
  - `multi_carrier_dpsk_config.hpp` (206): `MultiCarrierDPSKConfig`, `kMfskOverDbpskReadingDb`,
    `mc_dpsk_presets`.
  - `multi_carrier_dpsk_modulator.hpp` (67) and `multi_carrier_dpsk_demodulator.hpp` (500): the two
    classes, member layout unchanged. Constructors, accessors, the nested structs and the per-symbol
    helpers (`demodulateOneSymbol`, `noiseBinPowers`, `dpskPhaseError`, `logBesselI0`) stay inline.
  - New `src/psk/multi_carrier_dpsk.cpp` (1720, in `ultra_core`): the 25 large member functions
    (modulator: preamble / training / reference, `modulate`, `modulateMfsk`; demodulator: `process`,
    `reset`, `demodulateSoft`, `demodulateMfskSoft`, `jointMfskSoftBits`, the SNR and noise-bin
    estimators, ...). Bodies verbatim, one indent level less; only the declarators changed (class
    qualification, `static` and default arguments left on the declaration). They were compiled into
    every TU (and every test target's copy of the streaming decoder) that used them; now once.

**Verification:**
- Verbatim check (non-blank, non-`#include` lines, whitespace-stripped, old file vs union of new
  files): connection_policy - nothing removed, only the new files' `#pragma once`, namespace lines and
  header comments added; multi_carrier_dpsk - the only other differences are the 25 moved
  declarators (header declaration + qualified `.cpp` definition).
- Every new header compiles on its own (`-Wall -Wextra -fsyntax-only`); build clean, no new warnings.
- Machine code: the `__text` section of 24 of 27 compared objects (every `connection*.cpp`,
  `modem_engine`, `station_core`, the streaming encoder / decoder / OFDM decode, `waveform_factory`,
  ...) is byte-identical before and after. Three objects differ: `mc_dpsk_waveform`,
  `mcdpsk_data_combiner` and `streaming_mcdpsk_decode`. They used to compile the MC-DPSK member
  functions inline and now call them in `multi_carrier_dpsk.cpp`.
- `ctest --test-dir build -j2 -E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`:
  129/129 passed.
- `tools/replay_corpus.sh` before / after, `--compare`: IDENTICAL (30 bundles, every waveform family).
- Rebuild (Release, `-j2`, niced). Touching `multi_carrier_dpsk.hpp` rebuilds 294-296 TUs: 157 s
  before, 154 s after. Editing a demodulator body now rebuilds one TU (`multi_carrier_dpsk.cpp`) in
  7.7 s; before, that edit was a header edit and took the 157 s rebuild. Touching both old headers:
  170 s before, 165 s after.
- Docs: MODEM_INFRASTRUCTURE_MAP preamble names the umbrellas and where their symbols now live. Its
  `connection_policy.hpp:785/782/792` refs (stale before the split) now point to
  `connection_policy_rungs.hpp:128/138` and `connection_policy_timing.hpp:68`.

## 2026-12-05: the receive-decode path split into named stages (pure extraction, no behaviour change)

**Problem:** the decoder's main receive path was unreadable: `StreamingDecoder::decodeCurrentFrame`
was one 2360-line function that interleaved the PING window, the connected OFDM control-first peek
and burst descriptors, the MC-DPSK first-frame stages, false-lock gates, burst arming, peek
escalation, the frame decode with its recoveries, delivery and diagnostics, all sharing ~25 locals
and four capturing lambdas. `searchForSync` (899 lines), `decodeFrame` (428), `finalizeBurstGroup`
(404), `tryDemodulateNextBurstFrame` (264), `populateDecodeMetrics` (241), `accumulateBurstFrames`
(210) and `decodeMCDPSKFrameImpl` (201) had the same shape.

**Change (pure extraction):** each stage is a private member with a name that says what it does and
a short WHAT/WHY comment; the statements, their order, every condition, log line, lock scope and
callback are unchanged. The frame a decode works on is a `FrameDecodeAttempt` (and a search pass a
`SyncSearchAttempt`), both defined in their .cpp and forward-declared in `streaming_decoder.hpp`; a
stage that can end the frame returns whether it did and the caller returns. The capturing lambdas
became members (`resetDuringDecode`, `advancePastFalseOFDMLock`, `evaluatePingDecision`,
`emitPingFrame`, `tryEmitPingByChirpLock`, `decodeOfdmTurboFrame` for `decodeFixed`,
`salvageOneCodewordControlFrame` for `trySalvage`, `decodeFixedConnectFrame` for
`tryFixedConnectFrame`, `pushBurstMetricTemplate`). `commitSyncLocked` and its `*Locked` helpers run
inside the same `buffer_mutex_` scope as before.

| Function (file) | Lines before -> after | Stages extracted |
|---|---|---|
| `decodeCurrentFrame` (streaming_ofdm_decode.cpp) | 2360 -> 142 | `selectFrameSampleRequirement`, `copyFrameFromRing`, `holdTruncatedBurstFrame`, `preparePingWindow`, `decidePingAtWindow`, `runControlFirstOfdmPeek` (`acceptControlFirstCodeword`, `decodeControlFirstCodeword`, `certifyControlFrameCfo`, `consumeBurstDescriptor`, `applyBurstDescriptor`, `handOffDescriptorWarmSync`, `deliverControlFirstFrame`, `handleUnarmedBurstGroupMember`), `demodulateDataFrame` (`retryBurstMarkerFrameTiming`), `decodeMcDpskFirstFrameStages`, `rejectFalseLockOnWeakLlrs`, `decodeFastHandshakeStage`, `armBurstAccumulation`, `feedBackOfdmPilotCfo`, `peekMcDpskFirstCodeword`, `escalateConnectedOfdmPeek`, `recoverOfdmSmallControlFrame`, `recoverFrameAtNearbySync` (`recordSyncRecoveryStats`), `emitPingAfterFailedDecode`, `recordDecodeTimeAndMetrics`, `noteDecodedFrameFadingIndex`, `deliverDecodedFrame`, `samplesConsumedByFrame`, `updateFrameArrivalAfterDecode` |
| `decodeFrame` (streaming_ofdm_decode.cpp) | 428 -> 156 | `decodeMcDpskFrameWithUntrackedFallback`, `tryOfdmControlFastPath`, `probeOfdmFirstCodeword`, `decodeOfdmTurboFrame`, `chaseCombineTurboFrame`, `retryLoneDataFrameAtLowerRates`, `salvageOneCodewordControlFrame`; file-local `fixedFrameHeaderCwCount`, `kFrameEvidenceChi` |
| `searchForSync` (streaming_sync_acquisition.cpp) | 899 -> 70 | `fireAnchoredBurstBackstopIfDue`, `planSyncSearch`, `takeDeferredFutureSyncWindow`, `takeExternalChirpHintWindow`, `acquireSyncSearchWindow`, `runSyncDetectors` (`tryNarrowbandDualListenSync`), `deferSyncBeyondLiveAudio`, `acceptDetectedSync`, `observeBootIdleNoisePrefix`, `measureBurstNoiseReference` (`noteChirpSpanPowerSample`), `commitSyncLocked` (`rejectReplayedSyncLocked`, `armHalfOpenConnectFallbackLocked`, `syncCfoForAcceptedSync`), `noteSyncSearchMiss` |
| `populateDecodeMetrics` (streaming_sync_acquisition.cpp) | 241 -> 28 | `populateOfdmDecodeMetrics` (`noteDopplerCoherenceSnapshot`), `populateMcDpskDecodeMetrics` (`excludeImplausibleUsableSnr`) |
| `finalizeBurstGroup` (streaming_burst_interleave.cpp) | 404 -> 181 | `noteDeliveredGroupSpan`, `insertLateJoinHeadErasures`, `decodeBurstLogicalFrame`, `logBurstLogicalFrameDiag`, `deliverBurstGroupAsUnit`, `logBurstGroupEndDiag` |
| `tryDemodulateNextBurstFrame` (streaming_burst_interleave.cpp) | 264 -> 170 | `pushBurstMetricTemplate`, `copyBurstBlockFromRing`, `measureBurstBlockRms`, `foldBurstBlockLevel`, `predecodeBurstMember` |
| `accumulateBurstFrames` (streaming_burst_interleave.cpp) | 210 -> 83 | `burstGroupTimeoutMs`, `finalizeLateJoinGroupOnMemberSilence`, `timeOutBurstGroup`, `abortBurstGroupOnHardFailure`, `finalizeBurstGroupAtPhysicalTail` |
| `decodeMCDPSKFrameImpl` (streaming_mcdpsk_decode.cpp) | 201 -> 77 | `decodeFixedConnectFrame`, `decodeHandshakeMfskFrame`, `logMcDpskHeaderCrcFailure` |

The longest function in the four decode files is now `finalizeBurstGroup` (181 lines). The
searchForSync window constants (`CHIRP_MAX_SEARCH`, `LIGHT_SEARCH_SIZE`) moved to the file's
anonymous namespace, unchanged. Docs: `MODEM_INFRASTRUCTURE_MAP.md` file:line references into these
files refreshed and pointed at the helpers.

**Verification:** build clean (no new warnings); `ctest --test-dir build -j2 -E
"TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"` all pass; the replay corpus
(`tools/replay_corpus.sh`, 30 recorded station bundles across wideband / MC-DPSK / 500 Hz cases)
decodes IDENTICALLY before and after (`--compare`: every bundle the same frame sequence), checked
after each of the three largest splits and on the final tree.

## 2026-12-05: the OFDM presets are coherent; the default OFDM waveform is the production geometry; unused presets deleted

- `presets::balanced()`, which ModemEngine and the GUI app install, said `DQPSK` ("Differential for
  HF") and `presets::narrowbandOFDM()` said `DQPSK` ("Differential for fading"). Both bands are
  coherent-only (wideband since 2026-05-31, 500 Hz since 2026-11-10): the waveform ran QPSK, the
  preset named a modulation the band cannot carry. Both are QPSK now (link adaptation sets the
  session's modulation, rate and pilots afterwards; the raw presets keep their pilots off).
- `OFDMChirpWaveform()` (the factory's no-config OFDM_CHIRP construction, which
  `StreamingDecoder::setMode` uses until the session config arrives) built a 512-FFT / 30-carrier
  geometry no session ran; it builds `presets::balanced()` now.
- Deleted, no user anywhere: `presets::conservative`, `turbo` (256QAM, never carried on OFDM),
  `high_throughput`, `high_speed` (DQPSK), `narrowbandMCDPSK`, `forProfile`.
- Docs: CLAUDE.md Key Specifications note; the OFDMCarrierOrdering comment on the raw preset.

## 2026-12-05: tests drive the production protocol APIs; the test-only API is gone (R24); protocol leftovers

**Broken:** the protocol dead-helper sweep (2026-12-04) left API that only tests called. A test that
goes through a path production never takes proves nothing about production:
- `Connection::setMessageSentCallback`: nothing in production set it. `on_message_sent_` and its 10
  call sites were dead in production. 7 ConnectionAdaptive cases read message outcomes through it.
- `Connection`/`ProtocolEngine::sendMessages` (a batch send) and `setForcedFrameCodewords`. The batch
  put two messages in flight at once, which the live path never does: a second message waits behind
  the first.
- `SelectiveRepeatARQ::sendData` (two overloads): a wrapper of `sendDataWithFlags(data, NONE)`,
  61 test call sites.
- `v2::ControlFrame::makeProbe` / `makeKeepalive`: sample frames in tests; production sends neither.
- `v2::decodeSingleCodeword`: a reference decoder. The receiver decodes with its own codec
  (`withControlUnwhitening(LDPC)`, `frame_decoder.hpp`) and `robustDecodeSingleCW`.

Protocol leftovers:
- `rungForMCDPSKConfig` mapped DQPSK at sps 512 to STANDARD. No session runs sps 512:
  `ConnectionConfig::mc_dpsk_samples_per_symbol` is 1024 and is written only from rungs, all at 1024.
  The only other writer, `Connection`/`ProtocolEngine::setMCDPSKConfig`, had no caller.
- `wideOFDMControlModulationForData` priced OFDM control frames as DQPSK when the data modulation was
  differential. OFDM control frames are QPSK R1/4 on the air whatever the data
  (`streaming_control_profile::profileForDataMode`). Since ec58f610 an OFDM session commits only
  carried modulations, so the branch was unreachable. A run of the whole CTest suite with the branch
  instrumented never entered it.
- `configureArqForCurrentDataMode` capped the wideband window at the tone-ACK mask (16). It could not
  fire: `ofdmWindowSize` returns 8 or 16. Its comment still said "OFDM_NARROW 3".

**Changed:**
- Deleted: `setMessageSentCallback`, `MessageSentCallback`, `on_message_sent_` and its call sites;
  `Connection`/`ProtocolEngine::sendMessages`, `setForcedFrameCodewords`, `setMCDPSKConfig`;
  `SelectiveRepeatARQ::sendData` (both overloads); `ControlFrame::makeProbe` / `makeKeepalive`;
  `v2::decodeSingleCodeword` (both overloads); the sps-512 branch of `rungForMCDPSKConfig`.
- `wideOFDMControlModulationForData` is replaced by the constant `kWideOFDMControlModulation`
  (QPSK) at its 7 call sites.
- The dead window cap is replaced by a `static_assert` at `ofdmWindowSize`: no wideband window
  exceeds `kToneBurstAckWindowCapFrames`.
- Tests:
  - The 7 outcome cases read `setMessageTxStatusCallback`, the hook the GUI and TNC use (test helper
    `recordTerminalOutcome`: DELIVERED = true, FAILED = false). Every assertion is kept.
  - Empty requests: `sendMessage("")` and `sendBinary({})`.
  - The reentrant-abort case sends two `sendMessage`s: the first is submitted, the second queues. The
    abort fails both in order, then the replacement is submitted.
  - The tiny-capacity Protocol case asks for one codeword in its CONNECT
    (`ConnectionConfig::forced_cw_count`).
  - The 61 ARQ call sites use `sendDataWithFlags(data, v2::Flags::NONE)`.
  - Sample control frames: `makeTurnRequest` / `makeTurnover`.
  - FrameV2 and ControlFrameWhitening decode with the receiver's codec.
  - The Standard MC-DPSK timing pins are taken from the STANDARD rung (sps 1024) and equal Robust's.
  - The ConnectionAdaptive OFDM fixtures commit QPSK, as production does. `makeConnectedOFDM` and
    `makeConnectedNarrowOFDM` default to QPSK. The initiator/responder fixtures use
    `committedModulationFor`. One test's expectations change (`wideOFDMSackDelayMs`,
    `wideOFDMFrameTiming`, `computeWideOFDMAckTimeoutMs` at QPSK); they come from the live
    functions.

**Removed checks** (each pinned only a deleted API):
- ConnectionAdaptive `test_runtime_forced_cw_override_cannot_regrid_active_message` (3 checks): the
  runtime guard of the deleted setter.
- The batch-atomic rejection check (1).

**Verified:**
- Build clean, no new warnings.
- `ctest -E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`: 129/129 pass.
- Check counts before -> after: ConnectionAdaptive 985 -> 981 (-3 deleted guard test, -1 batch-atomic
  check), ConnectionPolicy 498 -> 498, SelectiveRepeatARQ 62/62 -> 62/62 tests, Protocol 25/25 -> 25/25,
  FrameV2 42 -> 42, ControlFrameWhitening 6 -> 6, DescriptorWindowAnchor / RxAuthority (9) /
  ArqToneburstFabrication (7) unchanged.
- Replay corpus (30 bundles) IDENTICAL before/after.

## 2026-12-05: diagnostics retention evicts whole sessions; test runs no longer record into the operator's Library (BUG-DIAG-SESSION-DIRS-NEVER-PRUNED)

**Broken:** a diagnostics session is a directory `sessions/<id>/` (audio, config, events, system)
plus its journal and summary files `session-<utc>-<id[0:6]>.jsonl / .txt`. `DiagnosticsRecorder::cleanupStorage`
counted, aged and evicted only those two files. The directories, with the session audio, were never
removed, so the storage cap (2 GB) and the 100-session / 30-day limits never applied to the bulk. On
a developer machine: 27,653 session directories, 44 GB in `~/Library/Application Support/ProjectUltra`.
Most came from test runs: `tools/tnc_scenario.py` and CTest UltraTncSimAudio launched `ultra_tnc` with
the operator's HOME, so every TNC sweep station recorded into the real Library. The GUI gate already
gave each station its own `ULTRA_DIAGNOSTICS_DIR`. An operator's own sessions (one per GUI/TNC start)
would have grown the same way without bound.

**Changed:**
- `cleanupStorage` builds whole sessions: each directory paired with its journal by the id prefix;
  a journal without a directory counts as a session of its own.
- Every pass (count 100, age 30 days, 2 GB cap) removes the directory (`remove_all`) with its files.
  The current session is always kept.
- `tools/tnc_scenario.py` gives each station `ULTRA_DIAGNOSTICS_DIR=<run out>/diagnostics/<station>`.
- CTest UltraTncSimAudio records into the build tree.
- The first start of a fixed build on a bloated machine prunes the backlog once, at startup.

**Verified:**
- `Diagnostics` new case: 130 sessions 0-129 h old plus one 40 days old, then the recorder starts.
  Exactly 100 directories remain (its own among them); the 31 oldest and the 40-day one are gone,
  directory and journal alike. 47/47 checks.
- ctest 129/129.
- TncScenarioShort passes, its stations record under `build/tnc_scenarios/Short/short/diagnostics`,
  and the Library gains no session.

## 2026-12-05: CLAUDE.md, INVARIANTS.md and the infrastructure map checked against the code (228 stale references fixed)

**Broken:** after the day's deletions (~4000 lines: dead functions, A/B switches, the decision-directed
channel tracker, the single-carrier DPSK module, the differential-OFDM residue), the three authoritative
docs still named code that is gone, pointed file:line references at the wrong lines, and stated
behaviour the code no longer has. A wrong 🟢/🔴 in the map causes a wrong deletion later.

**Method:** a script (kept outside the repo) extracted every backticked identifier, `ULTRA_*` knob, flag
and `file`/`file:line` reference and checked each against the tree at ff0a7326: the identifier exists in
src/include/tools/tests (and not only in comments or tests), the file exists, a file:line lands within a
few lines of the named thing, and a knob named as live is still read by `getenv` in src/tools. Every
flagged row was then read by hand against the code; the line refs were re-derived from the definitions.

| File | References checked | Broken | Fixed |
|---|---|---|---|
| CLAUDE.md | 257 | 28 | 28 |
| docs/INVARIANTS.md | 507 | 20 | 20 |
| docs/MODEM_INFRASTRUCTURE_MAP.md | 2652 | ~180 | ~180 |

The remaining flagged rows (~460 in the map) are intentional history: rows and register items that
record a deletion by name, CTest names, other-doc names in §8, shorthand (`_RATE`, `kRungIdx*`).

**Notable corrections:**
- CLAUDE.md, CRITICAL RULES (factually broken references only): the MC-DPSK invariants named
  `rxDecodeDPSK()` / `mc_dpsk_demodulator_->reset()` / `frame.cfo_hz` (replaced by StreamingDecoder
  2026-01-28): now `MCDPSKWaveform::process` → `setChirpDetected` per frame and
  `setFrequencyOffset(decode_cfo)` before every demod. The CFO feedback rule pointed at
  `streaming_decoder.cpp`; the feedback is `cfo_tracker_.ingestPilotCfo` in `streaming_ofdm_decode.cpp`
  and `streaming_burst_interleave.cpp`. Important Rules: the `ULTRA_BURST_TRANSPORT` opt-out is gone
  (2026-06-02), not "slated for removal".
- CLAUDE.md, behaviour: the MC-DPSK window is 1–3 (`kMcDpskMaxWindow`, the round-trip-safe cap since
  2026-07-01), not 1–5 (three places; the map twice); MC-DPSK DATA is the compact frame, not variable
  sequential codewords; the ConnectSnrPool admits data-aided MC-DPSK AND OFDM_BROADBAND wire readings;
  `kOfdmLegacyAnchorScaleOffsetDb` (8.70 dB) has one consumer, not three; `WaveformFactory::create(OFDM_CHIRP)`
  (the 512/30 default geometry) DOES have a live caller, `StreamingDecoder::setMode` on a switch into
  OFDM, before ModemEngine hands the decoder the session config; `ULTRA_MCDPSK_RATE_ADAPT` /
  `_COMPACT_FRAME` / `ULTRA_LATENT_ANCHORS` marked frozen/deleted; stale file:line refreshed
  (`rx_filter_`, presets, `frame_v2.hpp`), `channel_equalizer.cpp` → `_pilot`, `src/psk` single-carrier
  and the DD tracker named as deleted.
- INVARIANTS.md: INV-SIM-AWGN-001 and INV-CFO-001 locations (the equalizer split, the CFO tracker);
  INV-TONE-ACK-004 described an ABSOLUTE candidate floor that has been noise-referenced since 2026-11-10;
  INV-SNR-PAPR-001's prior is -2.9 dB under peak control (1.0 dB only with it off); INV-MOD-002 claimed
  OFDM_CHIRP is DQPSK without pilots and MC-DPSK always DQPSK; deleted switches noted on
  INV-TONE-ACK-002/005, INV-SCO-001, INV-DESC-WINDOW-001, INV-NARROW-ENTRY-001; renamed
  `setFixedFrameCodewords`, test `EvmRateSelector`. No invariant lost its mechanism (none RETIRED).
- Map, wrong classes: QAM32/QAM64 were 🔴 "no auto rung reaches them" (the climb reaches 32QAM R2/3 and
  64QAM R2/3-R3/4); the legacy PAPR clip was 🟡 PARKED (it never clips: it returns for every coherent
  modulation); the settling lead-in fill was 🟡 EXPERIMENTAL (on every chirpless group start); the tone
  ACK encoder 🟡 (every session). Deleted rows marked: §1 DD phase corrections, §2 short re-anchor
  preamble (2026-05-31), §3 BurstInterleaver and the ARQ-profile invariant (2026-11-29, RETIRED), the
  never-implemented DataFrame rate flags (bits 6-7 are the move epoch). ~130 file:line refs refreshed;
  knobs frozen 2026-11-28/29 marked (`ULTRA_SCO_TRACK`, `ULTRA_BURST_DESCRIPTOR`,
  `ULTRA_DESCRIPTOR_*`, `ULTRA_COHERENT_PAPR_DB`, `ULTRA_LTS_*`); six live tool knobs added to §6
  (`ULTRA_EXPERT_PHY`, `ULTRA_LOG_LEVEL`, `ULTRA_MEASURE_BURST_*`, `ULTRA_CHEST_NMSE_DUMP`,
  `ULTRA_CHEST_DELAY_SCAN`); §7 item 5e; §8 lists the other docs still naming deleted items
  (CFO_CORRECTION_FLOW, QUALITY_AUDIT, COVERAGE_MAP, PROTOCOL_V2, BUILD_SYSTEM, and design notes).

**Code leftovers (behaviour-neutral):**
- `StreamingDecoder::isRunning` deleted (no caller; a same-named `TNCServer::isRunning` hid it).
- `AudioEngine::setOutputGain` / `output_gain_` folded: all four calls passed 1.0f; the output callback
  writes the queued sample (`x * 1.0f == x`). The empty `if (first_render) {}` residue around one call
  went with it.
- `ofdm::stillFrameMaxMotion` deleted: no caller at all, not even a test. The static_assert in
  `connection_policy.hpp` keeps its check, with a message that no longer names it.
- `AudioRing::boundedCapacitySamples`: the `/2` stays (the RX ring's maximum stays 64 Mi samples), now
  with a comment saying why. It does not bind: every session asks 48 kHz x 600 s = 28.8 M samples.

**Verified:**
- Build clean, no new warnings (29 linker warnings before and after, no compiler warning).
- ctest 129/129 (`-E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`).
- Replay corpus IDENTICAL (15 cases, 30 bundles) against a baseline built from ff0a7326.

---

## 2026-12-05: a forced modulation the OFDM band cannot carry is committed as what it carries (BUG-FORCED-DIFFERENTIAL-OFDM-SPLIT)

**Broken:** a forced DQPSK/D8PSK profile, or QAM256, could commit itself to an OFDM session. Entry
points: `ULTRA_FORCE_DATA_MOD`, the GUI's expert list, `ultra_tnc --mod dqpsk` (no `--expert` needed), and
the responder's CONNECT and manual-accept paths. The waveform fell back to QPSK on the air while the
protocol kept the requested modulation: it priced the airtime and timeouts on the differential pilot grid
and bit count (D8PSK frames ~1.5x longer on the air than priced) and found no coherent rung for the
latent seed.

**Changed:**
- One rule in `include/ultra/ofdm_link_adaptation.hpp`: `isOfdmCarriedModulation` (BPSK, QPSK, 8PSK,
  16/32/64QAM) and `ofdmCarriedModulation` (the request if carried, else QPSK; AUTO passes through).
- `OFDMChirpWaveform`'s `isSupportedChirpModulation` is that rule.
- `connection_policy::committedModulationFor(mode, mod)` applies it on OFDM waveforms only, at three
  points: the responder's CONNECT handler, manual accept (before the CONNECT_ACK, with a warning), and the
  initiator's forced-profile conflict check.
- Both stations run the same rule, so the session connects on QPSK at both ends instead of splitting or
  aborting. MC-DPSK keeps DBPSK/DQPSK, its own modulations.

**Verified:**
- `Protocol`: forced DQPSK, D8PSK and QAM256 on a 20 dB handshake give OFDM, connected, QPSK at both ends.
- ctest 129/129; replay corpus IDENTICAL (no automatic session commits a modulation the band cannot
  carry).

## 2026-12-05: last dead-code sweep - 87 functions in gui/tnc/sim/tools/diagnostics/dsp; three always-constant modem members folded

- What was wrong: the whole-program `cppcheck --enable=unusedFunction` run (tests not counted as
  callers) still had 187 flags outside the modem core and src/protocol (src/gui widgets and audio,
  src/tnc, src/ptt, src/diagnostics, src/ota_channel_core, src/ota_simulator_service, src/replay,
  src/sim, src/audio, tools/). Most were live: cppcheck missed calls from the GUI app, the TNC tool
  and ota_simulator. The previous pass also left four follow-ups: three members that were always
  constant and an `IWaveform` virtual family with no caller.
- Method: each flag grep-verified across src/, include/, tools/ and tests/. Deleted only what had no
  caller anywhere, or only tests of the primitive itself; members made constant or write-only by a
  deletion went with it. Simulator code: only what nothing (ota_simulator, the GUI's sim client,
  tests) reaches.
- Deleted, 87 functions (53 flagged + 10 transitive or found alongside + 16 generic DSP + 8 core):
  - src/diagnostics (16): `DiagnosticsRecorder::isRunning`, `sessionId`, `diagnosticsDir`,
    `currentJournalPath`, `currentSummaryPath`, `EventBuffer::capacity`, `Pcm16Ring::capacitySamples` /
    `sampleRate` / `samplesWritten`, `AudioRing::rxDroppedSamples`; and the TX-audio recording path,
    which nothing ever enabled: `setTxAudioRecordingEnabled` had no caller, so `tx_audio_enabled_` was
    always false. Gone with it: `isTxAudioRecordingEnabled`, `recordTx` (its call in the SDL output
    callback), `AudioRing::pushTx` / `snapshotTx` / `txDroppedSamples` and the TX ring itself,
    `ReportOptions::include_tx_audio`, `BundleBuildInput::tx_audio`. The TX ring was allocated and
    zeroed at every session start, 600 s x 48 kHz x 2 B = 57.6 MB, and never written. The report
    manifest is byte-identical: its tx keys are now literals (`tx_audio_included: false`, zeros).
  - src/gui, not modem (25): `AudioEngine` `hasInputDevice`, `isLoopbackEnabled`,
    `getInputCaptureMode`, `setLoopbackSNR` / `getLoopbackSNR`, `resetNoiseSeed`, `isPlaying`,
    `getSampleRate`, `getOutputLevel`, `setInputGain` / `getInputGain`, `getOutputGain`. Then the
    loopback mode: `setLoopbackEnabled` was only ever called with `false`, so the TX->RX loopback
    branch, `addChannelNoise`, `loopback_enabled_`, `loopback_snr_db_` and `noise_seed_` went too
    (and `sim/awgn.hpp` left the GUI build). Also `input_gain_`, always 1.0 (`x * 1.0f == x`, the
    capture's gain stage folded), `output_level_` and `playing_` (write-only).
    `SerialPttController::portName` / `baudRate`; `FileBrowser::setFilter` (with `filter_`, always
    empty, and its filter block), `close`, `isVisible`; `SettingsWindow::wasJustClosed` (with the
    write-only `just_closed_`), `close`; `WaterfallWidget::getMinFreq` / `getMaxFreq` / `getMinDB` /
    `getMaxDB`.
  - src/ota_channel_core (10): `SimulatedChannel::getTxCFO`, `txBurstNormalizationEnabled`;
    `SnrProfileChannelModel::profile`;
    `FrequencyShiftChannelModel::cfoHz` (with the write-only `cfo_hz_`), `RxGainChannelModel::gainDb`
    (`gain_db_`), `RxBandpassChannelModel::lowHz` / `highHz` (`low_hz_`, `high_hz_`),
    `WattersonChannel::actualCFO`, `fadingAlphaForDiagnostics` (with `fading_alpha_` and the AR
    coefficient computed only for it - no RNG draw, so channel realizations are unchanged),
    `RngRoot::masterSeed`.
  - src/ota_simulator_service (2): `SessionCaptureWriter::WavWriter::sampleCount`;
    `UdpAudioPlane::host` (with the write-only `host_`).
  - src/tnc (1): the free `stateToString(State)`. src/ptt (1): `pttModeName`. src/replay (1):
    `modeLabel` (`compactModeLabel` is the live one).
  - tools/sim/cli_enums.hpp (7): `requireCodeRate`, `requireModulation`, `requireWaveformMode`,
    `requireChannelType`, and what only they used: `waveformChoices`, `channelChoices`, the CLI's
    `parseChannelType` (with `AllowAwgn`, the global `ChannelType` alias and the
    `ota_channel_core/models.hpp` include).
  - include/ultra/dsp.hpp + src/dsp/filters.cpp (16): the generic primitives only CTest DSPPrimitives
    used, testing themselves: `BiquadFilter` (the class, 8 functions), `FIRFilter::highpass`,
    `NCO::mix` (both overloads), `dsp::normalize`, `applyWindow`, `createWindow` (+ `Window`),
    `toDb`, `fromDb`. `dsp::rms` / `peak` stay: test_ofdm measures the live modulator's output with
    them. The test keeps its rms/peak, FIR, NCO and Hilbert cases.
- Part B (modem core):
  - `ModemEngine::last_rx_waveform_` was never written: the connected-but-handshake-incomplete TX
    branch now names `protocol::WaveformMode::MC_DPSK` (the handshake is MC-DPSK), member deleted.
  - MC-DPSK demodulator `cfo_initial_phase_` and `expected_data_bytes_` (always 0 since their setters
    went): `corr_origin_phase_ = cfo_initial_phase_` -> `= 0.0` (float 0 to double 0, the same value);
    the `expected_data_bytes_ > 0` branch of `processGotChirp` was never taken (size_t 0), so its else
    body stands alone; the resets went. Members deleted.
  - `IWaveform::hasEvmSnrEstimate`, `getEvmSnrDbEstimate`, `getCarrierMask` and their
    `OFDMChirpWaveform` overrides had no caller at all, through the interface or on the concrete type:
    removed. That left `OFDMDemodulator::hasEvmSnr` / `getEvmSnrDb` without a caller (the EVM selector
    consumes `takeEvmSnr`): removed; their members stay (`takeEvmSnr` reads them).
  - `ofdm::stillFrameMaxMotion` (test-only) stays: the static_assert message in
    `src/protocol/connection_policy.hpp` names it, and src/protocol was off limits.
- Kept by judgment (REMOVAL_BACKLOG "DONE 2026-12-05 - last sweep" lists each with its reason): test
  seams onto live state, the simulator's diagnostics getters and test-reached session API, the test
  fixtures `sim/awgn.hpp`, `phy::measurePaprDb`, `dsp::rms`/`peak` and `evaluatePingRMS`.
- Docs: MODEM_INFRASTRUCTURE_MAP §7 5c (the constant members are folded) and new 5d, two stale line
  refs (`ofdm_stream_processor.cpp`, `tnc_session.cpp`); REMOVAL_BACKLOG "DONE 2026-12-05 - last
  sweep"; AUDIO_SYSTEM.md (its loopback section and input-gain stage described deleted code).
- Verification: build clean, no new warnings; `ultra_gui`, `ultra_tnc` and `ota_simulator` build;
  `ctest -E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"` 129/129 pass;
  `tools/replay_corpus.sh` before/after (15 cases, 30 bundles) IDENTICAL.

## 2026-12-05: the decision-directed channel tracker deleted (measured), with the dead QPSK phase corrections and the never-enabled adaptive equalizer

**Why:** the coherent DD Kalman tracker refined each data carrier's channel estimate with
hard-decision observations Y/X_hat. It ran for 8PSK and 16QAM frames only, and since BUG-8PSK-001
(2026-05-29) only on a flat channel (fading index < 0.15). Its constants were hand-set:
kGoodDopplerSigmaFrac 0.05, a 30 % step clip, a 0.20 fallback, and posterior-odds gates whose LLR
scales were 2x (8PSK) and 1.6x (16QAM) the documented 9:1. The adaptivity register asked for a
modulation-general version. Measured first, against the two-sided Wiener pilot interpolation that
replaced the old estimator (2026-12-03). measure_ack_fer, AWGN, burst groups, 5 seeds x 12 groups,
frames recovered of 480, DD on / off:

| rung, SNR | DD on | DD off |
|---|---|---|
| 16QAM R2/3, 9 dB | 17 | 36 |
| 16QAM R2/3, 10 dB | 468 | 473 |
| 16QAM R3/4, 11 dB | 362 | 411 |
| 8PSK R2/3, 7 dB | 269 | 282 |
| 8PSK R2/3, 8 dB | 480 | 472 |

Every higher point is 480/480 on both. The pilots alone do at least as well everywhere but one point
(8 frames). The tracker did not earn its place, so it is deleted rather than generalized.

**Deleted:**
- `channel_equalizer_equalize.cpp`: the DD observation block, its gate constants
  (`kDdMinPosteriorOdds`, `kDdFullPosteriorOdds`, `kDdDecisionChiSq95`) and the min-|LLR| helpers.
- `channel_equalizer_pilot.cpp`: the Kalman merge and `dd_fading_max`. Each data carrier's estimate is
  now the pilot interpolation.
- The `dd_*` state and its resets.
- With them, two dead paths:
  - The QPSK/BPSK DD phase corrections: computed every symbol, applied only when scattered pilots
    are off, which no production config does.
  - The LMS/RLS adaptive equalizer: `ModemConfig::adaptive_eq_enabled` / `adaptive_eq_use_rls` /
    `lms_mu` / `rls_lambda` / `decision_directed` never set; `lmsUpdate`, `rlsUpdate`, `lms_weights`,
    `rls_P`, `ADAPTIVE_EQ_P_*`.
- `soft_demap::psk8MinAbsLLRNoClip` (test-only after the tracker), with its check in `OFDM`.

**Verified:**
- Build clean; ctest 130/130.
- Replay corpus IDENTICAL against 9201193b (no corpus bundle has flat-channel 8PSK/16QAM frames near
  the waterfall).
- GUI race, old d1067910 vs new, 8 KB: AWGN 15 s42/s43, AWGN 20 s42/s43, Good 20, Moderate 20. All six
  pairs identical in time and rung (51/51, 51/51, 47/47, 47/47, 55/55, 53/53 s); those links run above
  the waterfall, where the tracker changed nothing.

## 2026-12-05: 126 dead core functions deleted (cppcheck whole-program, verified by hand)

- What was wrong: a whole-program `cppcheck --enable=unusedFunction` run (tests not counted as
  callers) flagged 429 functions; 162 sat in the modem core (src/gui/modem, src/psk, src/sync,
  src/waveform, src/fec, src/dsp, src/ofdm, include/ultra; src/protocol and the equalizer /
  demodulator files under concurrent edit were left out). Each was grep-verified across src/,
  include/, tools/ and tests/: 80 are live or deliberate keeps (calls from the GUI app and the TNC
  tool cppcheck missed, virtual overrides, test seams and test oracles - REMOVAL_BACKLOG "DONE
  2026-12-05" lists them by reason); the rest had no caller, or only tests that pinned a leftover API.
- Deleted, 126 functions (82 flagged + 44 transitive or in a never-compiled header), per directory:
  - src/gui/modem (64): the never-included `waveform_state.hpp` (`WaveformState`, 23 functions); the
    acquisition-thread `FrameQueue` / `DetectedFrame` / `RxFrameState` of a design never built
    (`modem_types.hpp`, 9); `ModemEngine::setConfig` (with the `chirp_sync_` member it and the
    constructor built and nothing read), `setMCDPSKCarriers` on ModemEngine, StreamingDecoder and
    StreamingEncoder, `setDataCallback` (with `data_callback_` and its never-taken call in
    `notifyFrameParsed`), `setTurnaroundDelay`/`getTurnaroundDelay`, `setLastRxWaveform`/
    `getLastRxWaveform`, `isHandshakeComplete`, `getMCDPSKThroughput` and other uncalled accessors;
    StreamingDecoder `getLastSyncQualityDb` (with the write-only `last_snr_`), `getMode`,
    `getCarrierMask`, `resetDetectedBandwidth`, two uncalled `*ForTesting` hooks; StreamingEncoder
    `getMode`, `getOFDMConfig`, `getLastPaprReductionMeasurement` and three more getters.
  - src/sync (17): the legacy single-chirp `ChirpSync` API - `detect`, `detectRobust` /
    `detectCFOTolerant`, `estimateCFO`, `detectWithCFO`, the three template getters and the
    correlation / phase helpers only they used (`computeCorrelation`, `computeComplexCorrelation`,
    `computeTemplateCorrelation`, `estimateCFOInternal`, `generateChirpPhase`), ~390 lines;
    `CFOTracker::revokeWarm`; `frame_arrival_policy::phaseAfterSuccessfulFrame` /
    `phaseAfterSyncMiss` (superseded by `SyncController::derivePhase`);
    `SyncController::ackListenSuppressDataSync`.
  - src/fec (13): `CodecFactory`'s registry / name-lookup API (`createByName`, `nameToType`,
    `getAllCodecs`, `getAvailableCodecs`, `getCodecInfo`, `isImplemented`, `typeToName`,
    `getDefaultType`/`getDefaultName`, `createDefaultCodec`, the registry, `CodecInfo`) - it served
    the reserved codecs deleted 2026-12-04 (R4); `create()` stays. `LDPCDecoder`'s `checkParity`.
  - src/psk (12): MC-DPSK presets `level5`, `level6`, `level7`, `level9`, `level10`, `level11_ultra`,
    `level12_ultra`; the demodulator's `isFrameReady`, `setCFOWithPhase`, `getLastChirpCorrelation`
    (with `last_chirp_corr_`), `setExpectedDataBytes`; the modulator's `getChirpSync`.
  - src/waveform (10): `WaveformFactory::getAvailableModes`, `isSupported`, `getModeName`, `getMinSNR`,
    `getMaxThroughput`, `recommendMCDPSKCarriers` (SNR-only tables superseded by waveform_selection);
    `rungCmdCrcSpanRequired`, `costasDibits`, `ToneBurstEncoder::currentPhase`,
    `ToneBurstAckMonitor::totalSamplesFed`.
  - include/ultra (8): `ofdm_link_adaptation::calculateMaxDataRate` (the legacy Modem API's last free
    function), `recommendedBurstGroupSize` (8 on every path), `minSamplesForCWCount`;
    `setPhyDiagnosticsLogPath` (with `g_phy_diag_log_path`: `ULTRA_PHY_DIAG_LOG` is the only switch);
    `setLogStationTag` (with the never-set `g_log_station_tag` and its log-prefix branch);
    `Interleaver::getPermutation/getRows/getCols`.
  - src/dsp (1): `ImpulseBlanker::envelope`. src/ofdm (1): `DopplerCoherenceEstimator::refLagSeconds`.
- Tests trimmed with them (cases that pinned only deleted code): CodecFactory registry/lookup,
  OFDMLinkAdaptation rate estimate and burst-group checks, StreamingBufferPolicy
  `test_warm_sync_phase_transitions` (the live hysteresis stays pinned by SyncControllerPhase), four
  `rungCmdCrcSpanRequired` EXPECTs; WaveformPolicy's factory case now checks `create()` (production
  modes built, reserved modes nullptr).
- Comments that named a deleted function were corrected (cfo_tracker.cpp, chirp_sync.hpp,
  streaming_decoder.hpp, modem_engine.cpp, tone_burst_payload.hpp). Left as found, now constant:
  the MC-DPSK demodulator's `cfo_initial_phase_` and `expected_data_bytes_` (always 0); and
  `ModemEngine::last_rx_waveform_` was never written before this change either (the handshake TX
  branch always reads MC_DPSK).
- Docs: MODEM_INFRASTRUCTURE_MAP §3 codec row, §5 factory rows, §7 item 5c, file:line refs into the
  shortened files; REMOVAL_BACKLOG "DONE 2026-12-05" (deleted scope + the 80 kept, by reason).
- Verification: build clean (no new warnings); `ctest -E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`
  all pass; `tools/replay_corpus.sh` before/after (15 cases, 30 bundles) IDENTICAL.

## 2026-12-05: the differential-OFDM window and padding residue removed (protocol)

- **What was there:** OFDM has been coherent-only since 2026-05-31 (`isSupportedChirpModulation` rejects
  DBPSK/DQPSK/D8PSK; the waveform falls back to QPSK), but the wideband ARQ window and the burst flush
  still branched on DQPSK/D8PSK: `isHighThroughputOFDMMode` (DQPSK/D8PSK at >= R1/2),
  `isSpeculativeHighRateOFDM` (DQPSK/D8PSK above R1/2), `shouldPadHighRateFadingBurst`,
  `shouldPadBurstGroup`, `ofdmWindowSize`'s differential tail (16 at R1/2, and at R2/3+ only when
  near-AWGN) with its `near_awgn_ofdm` parameter, `ofdmWindowSizeForChannel` (its fading and SNR fed only
  that parameter), `kHighThroughputOFDMWindowFrames`; in `connection_arq.cpp` `shouldPadPartialOFDMBurst`
  (both its branches go through the DQPSK/D8PSK predicates) and `isFinalDataFrame`, which gated a
  `flushBurstBuffer` block padding a partial burst to a multiple of `kBurstGroupFrames` with ULPAD frames.
  For any modulation other than DQPSK/D8PSK each predicate is false and the window is the coherent
  rule's, for every rate and file state. All deleted (`ofdmAckBatchSize` also lost a parameter it ignored;
  it returns 0).
- **What remains:** `ofdmWindowSize(mod, rate)` = `kCoherentWideOFDMWindowFrames` (16) for a coherent
  modulation at rate >= R2/3, else `kWideOFDMWindowFrames` (8) - the old result for every coherent
  (mod, rate) and for DBPSK/16-FSK: an exhaustive old-vs-new comparison over every Modulation x CodeRate x
  near-AWGN value (208 cells) differs only at DQPSK/D8PSK R1/2..R5/6, the only cells the old padding
  predicates ever fired on. Its four callers (`configureArqForCurrentDataMode`,
  `latentRateCandidateGeometryFor`, `startupProbeHasSufficientPayload`,
  `authorityClimbHasSufficientPayload`) call it directly; the window's `rateSelectionSnrDb()` read is gone
  with the parameter it fed. `isNearAwgnOFDM` stays (`recommendCWCountForChannel`), as do
  `kBurstGroupFrames` (the encoder's default group size) and the silent-singleton descriptor pad.
- **Behaviour:** none for an automatic session or a coherent forced profile. The one state that changes is
  a FORCED DQPSK/D8PSK profile on an OFDM session (GUI expert modulation, `ultra_tnc --mod dqpsk`,
  `ULTRA_FORCE_DATA_MOD`, or the CONNECT field), which already runs QPSK on the air
  (BUG-FORCED-DIFFERENTIAL-OFDM-SPLIT, new): its window is 8 (was 16 at R1/2 and near-AWGN R2/3+) and its
  partial bursts are no longer padded. Not guarded here: the profile enters at several places and refusing
  it changes the CONNECT_ACK.
- **Stale items fixed:** the RX-AUTHORITY comment (`connection_rate.cpp`) said the receiver maps its
  observation through `selectCoherentOFDM`'s anchor tables; the LatentRateController and the
  EvmRateSelector decide (the ladders only seed the latent prior). CLAUDE.md and the infrastructure map
  stated the differential window rule ("up to 16 on near-AWGN DQPSK/D8PSK >= R1/2"); they state the
  coherent rule. REMOVAL_BACKLOG and the map still listed `ConnectFrame::makeDisconnect` as a candidate;
  deleted in `bc102c4e`.
- **Investigated, unchanged:** `rungForMCDPSKConfig` maps sps 512 to STANDARD while
  `ladderRungForId(STANDARD)` says sps 1024. Unreachable: `ConnectionConfig::mc_dpsk_samples_per_symbol`
  defaults to 1024 and is written only by `applyDataMode` from a rung (every MC-DPSK rung is 1024) and by
  `Connection::setMCDPSKConfig`, whose only caller `ProtocolEngine::setMCDPSKConfig` has none.
- **Tests:** ConnectionPolicy pins the window for QPSK R1/4/R1/2/R2/3/R5/6, 8PSK R3/4, 16QAM R1/2/R2/3 and
  64QAM R3/4 against the constants (and that a non-coherent modulation never widens it); its window-16
  ACK-timeout coverage checks run on QPSK R2/3 at the coherent window for 4/6/8 codewords; the DQPSK
  window, predicate and padding checks are deleted. ConnectionAdaptive's two MODE_CHANGE window tests run
  QPSK R2/3 (16) -> QPSK R1/4 (8) instead of DQPSK R1/2 -> R1/4.
- **Verification:** build clean (no new warnings); `ctest --test-dir build -j2 -E
  "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"` 129/129 passed (ConnectionPolicy
  498/498, ConnectionAdaptive 985/985 checks); `tools/replay_corpus.sh --compare` IDENTICAL (30 bundles;
  the corpus replays the decoder only, so it proves the PHY path untouched, not the protocol change).

## 2026-12-04: `tools/radio_passband.py` and the radio bench checklist

- New tool: a radio's audio passband at the modem's own tones, from recordings. `probe` writes 60 s of
  band-limited white noise (50-3800 Hz, ~11 dB crest so a peak-limited transmitter's ALC stays quiet);
  `analyze --rx X.wav` reports the Welch PSD response (dB re the 500-2500 Hz median) at each of the 59
  wideband and 21 narrowband tones, the -3 / -10 dB edges and the equivalent `--rx-filter LO-HI`;
  `--ref Y.wav` (the receiver's band noise) divides the receive filter out of a recording of another
  radio's transmitted probe, leaving the transmit filter. Reads 16/24/32-bit PCM and float WAV at any
  rate, numpy only.
- Checked: one rig's DATA-mode band-noise recording (2026-12-01) reads 363-2941 Hz at -3 dB, 5 of 59
  wideband tones below -3 dB, 141 Hz at -13.8 dB - the passband measured by hand that day. Synthetic
  chain (TX 300-2700 through an RX 352-2953 filter, with --ref) reads the TX filter back as
  316-2684 Hz at -3 dB.
- `docs/RADIO_BENCH_CHECKLIST.md`: measuring two radios' passbands and a two-radio bench session
  through dummy loads (what it tests and what it does not).

## 2026-12-04: the single-carrier DPSK module deleted (R8); cleanup register brought up to date

- `src/psk/dpsk.hpp` (1169 lines: `DPSKModulator`, `DPSKDemodulator` with a Barker-13 preamble,
  `dpsk_presets`) was never an `IWaveform` and no path modulated or demodulated with it. It was still
  compiled into every ModemEngine user through `modem_engine.hpp`, for one member,
  `ModemEngine::dpsk_config_` (`dpsk_presets::medium()`), which two log lines read: "DPSK mode active:
  4-PSK, ... bps" and "DPSK connect mode" printed the unused single-carrier preset while the session ran
  MC-DPSK. The header, the member and its two assignments are deleted. The MC-DPSK log line now prints
  the MC-DPSK carriers, symbol length and data modulation, and the OFDM_CHIRP line no longer calls the
  coherent OFDM "DQPSK (differential)" (wrong since 2026-05-31) but prints the data modulation.
  CLAUDE.md's waveform table loses its SC-DPSK row.
- MODEM_INFRASTRUCTURE_MAP §7: items 7b, 9b-9e and 10 still described knobs that were frozen
  2026-11-28/29 (be47cff0, 8fe92b8f) as open work. Each is re-verified against the code and marked done
  with what is live: the trough deferral, the below-window salvage, the move-epoch and the
  descriptor-committed mode switch are permanent. The Wiener priors are derived per frame (Doppler from
  the frame's pilots, delay spread from the LTS verdict). The `have_burst_descriptor_` leak paths all
  clear the latch now.

**Verify:** build clean; ctest 130/130; replay corpus IDENTICAL against e45c8356 (`/tmp/fp_mi_carry`).

## 2026-12-04: the peak-control clip is carried per carrier, before the MI pooling (BUG-MI-PEAK-CARRY-AFTER-POOLING)

**Broken:** the EVM rate selector judges every rung on the frames it received, which were sent at the
current rung. Peak control clips each rung at its own headroom (a QPSK R1/2 frame: h 1 dB, clip floor
D 12.85 dB, +6.84 dB power; 64QAM R3/4: h 6 dB, D 24.94 dB, +4.10 dB), so the selector carries the
frame's SNR to the target rung's clip. The multi-carrier effective SNR (INV-RATE-EVM-004) pooled the
carriers' mutual information FIRST and then shifted the pooled SNR by the carry (-3.72 dB threshold
shift for 64QAM R3/4 on QPSK R1/2 frames). The pooling is nonlinear: the shift credited carriers a
filter or a fade erased with what only the live ones gain. CTest with production peak control, 15 of
59 carriers erased at a true 20 dB: P(64QAM R3/4) 0.9999 (found by the 2026-12-04 knob-cleanup
agent: EvmRateSelector only passed with ULTRA_PEAK_CONTROL=0).

**Changed:** the frame's carriers travel to the selector instead of five pooled numbers
(`FrameCarrierReadings`, ultra/types.hpp: per-carrier DD reading + usable weight + the frame's
constellation; `OFDMDemodulator::takeFrameCarriers` -> `IWaveform::takeFrameCarriers` ->
`DecodeResult::frame_carriers` -> `last_group_frame_carriers_` -> `ModemEngine::getLastGroupFrameCarriers`
-> `Connection::setBurstFrameEvms` -> `EvmRateSelector::observeGroup`). `observeGroup` computes every
rung's effective SNR per frame (`rungReadings`): each carrier's true SNR is carried to the target rung's
clip (`effective_snr::ClipCarry`: 1/theta = (1/gamma - 1/D_f) G_f/G_r, gamma_r = 1/(1/theta + 1/D_r);
`peak_control::invSdrLinear` / `powerGainLinear`) and then pooled. The window ring holds per-rung
readings; `frameSuccessOn` applies no further carry. Identity on the frame's own rung and with peak
control off, so the calibrated gaps (measured on each rung's own frames) are untouched.
`measure_ack_fer --frame-log` logs the same five uncarried columns as before.

**Verified:** new CTest EvmRateSelectorClipped (production peak control): flat frame = the clip model
(QPSK R1/2 12.59 dB true -> 64QAM R3/4 20.39, model 20.39); P(64QAM R3/4) 1.0 all carriers live, 0.011
with 15 of 59 erased (was 0.9999); QPSK R1/2 still 1.0. ctest 130/130; replay corpus IDENTICAL (the
change is in rate selection only). GUI race old (015752ee) vs new, 8 KB seed 42, FT-891 shape
352-2953 / 300-2700 / no filter x AWGN 15, AWGN 10, Good 15, Moderate 20: the same rung decisions in
all 12 pairs; 10 within 0-3 s; Moderate 20 no filter 53 -> 71 s on one lost tone ACK (BRAVO sent it at
44.2 s, ALPHA timed out at 55.6 s), not a rate decision. Neutral on these cases: the over-prediction
needs erased carriers while the link sits several rungs below the target.

## 2026-12-04: the last PHY A/B switches deleted (pilot spacing, chest noise scale); every remaining knob classified

**Why:** operator decision (2026-12-04): defaults are the only path. The 12-feature cleanup earlier
today (015752ee) left two candidates; a scan of every `getenv("ULTRA_...")` in src/ and include/ found
no other A/B / experiment switch. Zero behaviour change under the defaults.

**Deleted (the getenv, the off/experiment branch and the helpers only it reached):**
- `ULTRA_R12_PILOT_SPACING`, `ULTRA_R23_PILOT_SPACING`, `ULTRA_R34_PILOT_SPACING` - the coherent pilot
  grid is the per-rate default of `ofdm_link_adaptation::recommendedPilotSpacing` only (sp8 at R1/2,
  R2/3, R3/4; sp5 at 32/64QAM R3/4 and in the R1/4-R1/3 survival band; differential grids unchanged);
  the `envSpacing` lambda (no other caller) is gone. The grid is part of the air format (both stations
  derive it from the signaled mod/rate), so the override was a lockstep A/B lever only. The per-rate
  switch stays: it is not one constant for every rate.
- `ULTRA_CHEST_NOISE_SCALE` - the default-off experiment that doubled the decode-path LTS noise;
  `chestNoiseScaleFixEnabled` and the `<cstdlib>` include it alone needed are gone,
  `noise_variance = lts_noise_var` (`channel_equalizer_lts.cpp:629`) is the only assignment. The 3.01
  dB decode-path scale is still a fact of the shipped path and stays documented (assignment site; I1
  in `noise_variance_contract.hpp`): the LTS-difference estimate is the averaged two-LTS variance
  sigma_bin^2/2, the meter path doubles it, the decode path does not. Its effect on the LLRs is bounded
  by the always-on measured total-error noise (`measured_llr_noise.hpp`: each cell's LLR sigma^2 is
  max(model, measured residual floor)); the MMSE regulariser and erasure gate still see the halved
  value, which measured a wash (2026-07-29, before that floor existed). Not "fixed": that is a
  behaviour change that needs its own measurement. The contract's register file:line (all stale) were
  refreshed and a `softGrayZone` consumer that no longer exists was dropped.

**Kept (every other `ULTRA_*` read in src/ and include/, by class):**

| Class | Knobs |
|---|---|
| Operator / rig setting | `ULTRA_AUDIO_BUFFER`, `ULTRA_TX_LEADIN_MS`, `ULTRA_TX_TAIL_MS`, `ULTRA_TX_ACK_LEADIN_MS`, `ULTRA_ALC_MAX_DRIVE`; rig calibrations of measured thresholds: `ULTRA_ALC_LOW_DB`, `ULTRA_ALC_CLIP_CF_DB`, `ULTRA_OFDM_FLOOR_AWGN_DB`, `ULTRA_OFDM_FLOOR_GOOD_DB` (a real radio's distortion moves the OFDM waterfall) |
| Bench switch | `ULTRA_PEAK_CONTROL`, `ULTRA_PAPR_SNR_CORRECTION`, `ULTRA_RX_BLANKER`, `ULTRA_SOFTWARE_ALC` |
| Forced mode / diagnostic override | `ULTRA_FORCE_WAVEFORM`, `ULTRA_FORCE_DATA_MOD`, `ULTRA_FORCE_DATA_RATE`, `ULTRA_FORCE_MCDPSK_RUNG`, `ULTRA_LOCK_RATE`, `ULTRA_FRAME_CW`, `ULTRA_MAX_OFDM_RATE`, `ULTRA_MAX_BURST_AIRTIME_MS`, `ULTRA_MCDPSK_WINDOW_CAP`, `ULTRA_DIAG_FORCE_SYNC_CFO` |
| Simulator | `ULTRA_SIM_PAPR_PENALTY`, `ULTRA_SIM_TX_PEAK`, `ULTRA_CHANNEL_DELAY_MS`, `ULTRA_CHANNEL_DOPPLER_HZ` |
| Logging / diagnostic | `ULTRA_PHY_DIAG_LOG`, `ULTRA_BURST_RMS_DIAG`, `ULTRA_CARRIER_SENSE_DEBUG`, `ULTRA_E2E_DEBUG_LOG`, `ULTRA_EQ_TRACE`, `ULTRA_GENIE_DEBUG`, `ULTRA_GENIE_VERIFY`, `ULTRA_HARQ_DEBUG_LOG` (+ `_SEQ` / `_CW` filters), `ULTRA_TONE_ACK_TRACE`, `ULTRA_TXLAT_DIAG`, `ULTRA_DIAGNOSTICS_DIR`, `ULTRA_GUI_OPERATOR_EVENT_DRAIN_LIMIT` / `_EVENT_QUEUE_LIMIT` / `_LOG_SUPPRESS`, `ULTRA_TNC_ACCUM_PROBE`, `ULTRA_TNC_FLUSH_LOG` |

**Tests:** none set, pinned or exercised either knob; no gate script, tool or CTest `ENVIRONMENT` set
them. Nothing to rewrite.

**Docs:** MODEM_INFRASTRUCTURE_MAP §6 intro and the two knob rows (REMOVED, with the surviving
default's file:line), §8; REMOVAL_BACKLOG DONE section + completed row (and the earlier KEEP note on
`ULTRA_CHEST_NOISE_SCALE`); `noise_variance_contract.hpp` I1 and register. CLAUDE.md never named them.

**Verify:** build clean (no new warnings); `ctest --test-dir build -j2 -E
"TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"` 129/129 passed; replay corpus
(`tools/replay_corpus.sh`, 15 cases / 30 bundles, base 015752ee vs this change): IDENTICAL.

## 2026-12-04: the protocol layer's dead rate/timing helpers and tables (transitive sweep, no behaviour change)

**Broken:** months of feature removals left functions, tables and constants in `src/protocol/` that no
production code reaches. A first pass that looked only for names used outside their defining header
listed ~35 candidates, but half of them are live through an in-header caller (`classifyFading`,
`selectOFDMCodeRate`, `selectNarrowCoherentOFDM`, `ofdmCodeRateValue`, `forcedDataCodeRateFromEnvironment`,
`fallbackOFDMCodeRateDescriptor`, `designDopplerForFadingIndex`, `dialEquivalentSnrDb`,
`connectAffineCorrectionDb`, `mcDpskLadderRung`, `ofdmEntryFloorFor`, the MC-DPSK and OFDM timing
builders, ...). This sweep is transitive: every namespace-scope definition of every protocol header
and every function of the protocol `.cpp` files, with an edge for each reference; a symbol is live only
if a chain reaches it from code in `src/`, `include/` or `tools/` that is not itself dead. Test
references never make a symbol live.

**Deleted (no production caller; the tests or test cases that existed only to pin them went too):**
- `waveform_selection.hpp`:
  - `kCoherentLadder`, the QPSK-only "reference" ladder (only a test read it; its one test asserted
    16QAM R3/4 is disabled there, while the production ladder enables it on Good at 27 dB). The
    production ladder `kCoherentLadderPsk8Exp` is renamed `kWideCoherentLadder` (beside
    `kNarrowCoherentLadder`); the QPSK anchor comments moved onto its rows.
  - `kOFDMEntryFloorAwgnDb` / `kOFDMEntryFloorGoodDb` (8 dB): not entry floors since the
    `ULTRA_FAST=0` arm went (the entry floors are `ofdmEntryFloorAwgnDb()` 0.5 / `ofdmEntryFloorGoodDb()`
    2.0); their only reader was the floor row of the ladders, whose thresholds only mark the row
    enabled (`selectCoherentOFDM` returns QPSK R1/4 below every anchor). The row now holds the literal
    8.0 / 8.0 with their measurement note.
  - `kAnyFadingIndex`, `kNoRateSnrDb` (no reference at all).
  - `forcedDataModulationFromEnvironment` (test-only; `forcedDataProfileFromEnvironment().modulation`),
    and `EnvironmentForcedDataProfile::modulation_present` / `code_rate_present` (written, read only by
    a test).
  - The EVM demote floors `evmUsableFloorDbForRung`, `kEvmDemoteHoldMarginDb`,
    `highestRungSupportedByEvm`: their consumer, the EVM demote, went with the SNR-anchor ladder
    (2026-11-25, R14); the dead-rung veto is `EvmRateSelector`'s own. Values (usable EVM dB, OTASim
    AWGN forced-rung sweep): QPSK R1/4 6.5 (unmeasured), R1/2 8.5, R2/3 9.4, R3/4 12.5; 8PSK R2/3 13.7,
    R3/4 15.5 (interpolated); 16QAM R1/2 14.9, R2/3 16.7, R3/4 19.5 (extrapolated); 32QAM R2/3 20.5.
  - `kMeasuredFerFloor` / `rungFerFloorDb`, kept since 2026-11-24 as "the measurement a per-class
    theta_r should be fitted from" (REMOVAL_BACKLOG R12 KEEP). The reason lapsed: the latent controller
    works on every class without a per-class table, the EVM/mutual-information selector's thresholds
    are class-free, and the table describes the old 4-codeword LDPC frame at LONG CP (data frames are
    one turbo codeword now). The measurement, for the record - SNR (dB) at which each rung first
    reached <= 10 % FER, `measure_ack_fer`, SNR 6-28 step 2, seeds {7, 11}, n = 80 per point; "-" = no
    swept SNR reached 10 % (every Moderate cell: an SNR-independent ~14-19 % floor):

    | rung | AWGN | Good | Moderate |
    |------|------|------|----------|
    | QPSK R1/4 | 6 | 12 | - |
    | QPSK R1/2 | 6 | 14 | - |
    | QPSK R2/3 | 8 | 16 | - |
    | QPSK R3/4 | 8 | 20 | - |
    | 8PSK R2/3 | 14 | 22 | - |
    | 8PSK R3/4 | 14 | - | - |
    | 16QAM R1/2 | 14 | 20 | - |
    | 16QAM R2/3 | 16 | - | - |
    | 16QAM R3/4 | 16 | - | - |
  - `rungSpectralEfficiency`, `goodputBreakEvenDeliveredFraction` (the goodput-graded crater, deleted
    2026-11-25 with `ULTRA_CRATER_GOODPUT_GRADE`).
  - `previousOFDMRateDescriptor`, `nextOFDMRateDescriptorToward` (the sender-side code-rate climb/drop
    they stepped is gone - the receiver commands the rung; no reference at all).
- `connection_policy.hpp`: `postProcessedTxDurationMs` (no reference), `kNarrowOFDMBurstFrames`
  (tests only; `narrowOFDMBurstFrames(cw)` is what production reads), `kFixedFrameCodewords`,
  `kOFDMBurstAckBatchFrames`, `kResponderHandshakeFailSafeMs` (no reference), the affine-fit "golden"
  constants `kConnectAffineFitSlope` / `kConnectAffineFitInterceptDb` / `kConnectEntryReadingSigmaDb` /
  `kConnectEntryCalibCount` (tests only; the derivation stays in the comment and the test pins the
  deployed `kConnectAffineDialEquivDb` = 20 - 3.14/sqrt(48)), `isHighThroughputOFDM` and
  `isBurstGroupedOFDMMode` (tests only; the burst-grouping checks now test `isSpeculativeHighRateOFDM`,
  the predicate `shouldPadHighRateFadingBurst` calls), `wideOFDMSlidingSackDelayMs` (tests only:
  `configureArqForCurrentDataMode` computes the same data + ACK + coalesce delay inline; the tests
  now check that formula).
- `traffic_profile.hpp` (the traffic-class profile selector, never wired into the encoder) with CTest
  TrafficProfile; `file_stream_header.hpp` (`FileStreamHeader`, the transfer header of the one-way
  file burst stream of the 2026-05-26 design, never sent).
- `descriptor_window_anchor::reconstructBase` (tests only; production uses `baseDistance`).
- `frame_v2`: `ladderRungIdToString`, `MAX_CODEWORDS`, `HEADER_CW_PAYLOAD_SIZE`,
  `DATA_CW_PAYLOAD_SIZE`, `MAX_PAYLOAD_V2`, `FIXED_FRAME_CODEWORDS` ("source compatibility" alias of
  `kDefaultFixedFrameCodewords`), `getVariableFramePayloadCapacity`; the multi-codeword decode
  leftovers of the deleted codeword-level repair: `decodeCodewordsWithLDPC`, `identifyCodeword` /
  `CodewordInfo` / `CodewordType` / `isHeaderCodeword` / `isDataCodeword` / `getDataCodewordIndex`,
  `CodewordStatus::getNackBitmap` / `countFailures` / `getExpectedCodewords` / `mergeCodeword` /
  `initForFrame`; `NackPayload::countFailed`, `ChannelReport::getConditionName`,
  `PHYMaskHeader::validate` (tests use `deserialize().has_value()`). The NACK -> retransmit -> merge
  and out-of-order-codeword tests went with them; the LDPC round-trip tests decode each codeword with
  `decodeSingleCodeword`.

**Kept although it looks dead:** the `kOFDMCodeRateDescriptors` R5/6 row (a forced
`ULTRA_FORCE_DATA_RATE=R5_6` session reads it: `ofdmWindowSize`, `recommendCWCount`,
`estimateWideOFDMRawBps`); `FrameFlags::MORE_DATA` (a wire value); test-only API that tests use as
fixtures or observation hooks - `Connection::setMessageSentCallback`, `sendMessages`,
`setForcedFrameCodewords` (and the `ProtocolEngine` pass-throughs), `SelectiveRepeatARQ::sendData`,
`ControlFrame::makeProbe` / `makeKeepalive`, `v2::decodeSingleCodeword` - queued as REMOVAL_BACKLOG R24.

**Docs:** CLAUDE.md said `selectOFDMCodeRate()` is "the single source of truth for code-rate
selection"; it is the rate half of the CONNECT-time wideband pick, and in a session the receiver
authority chooses the rung - CLAUDE.md, PROTOCOL_V2.md, RATE_LADDER_ANCHORS.md, the map (§7 item 8
rewritten, 5c, §8, the knob rows) and REMOVAL_BACKLOG (R12 / R14 notes, R24, completed row) corrected.

**Verified:** build clean (no new warnings); `ctest --test-dir build -j2 -E
"TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"` 128/128 passed (CTest TrafficProfile deleted); replay corpus
(`tools/replay_corpus.sh`, 30 bundles) IDENTICAL against 015752ee.

## 2026-12-04: an MC-DPSK control frame at another rung decodes at the control stage (BUG-MCDPSK-OTHER-RUNG-CONTROL-WAITS)

**Broken:** the staged first slice of a connected compact MC-DPSK sync (2026-11-27) tried a frame
header only at the receiver's configured rung. A control frame keyed at another rung of the ladder (a
TURN_REQUEST / TURNOVER / DISCONNECT at the sender's rung when the receiver's command was lost, or the
receiver has not configured it yet) failed the control stage and the data stage, then failed every
DPSK rung at the full span with energy in its data section, so the decoder waited a 16-FSK frame's
span (~10.5 s of audio from the sync) before the constellation retry found it. The 2026-11-27 entry
said such a frame "loses nothing but one LDPC decode"; it lost ~7 s. `StreamingMCDPSK` hid it by
feeding 8 s of audio after the frame.

**Changed:** `StreamingDecoder::decodeMcDpskFrameAtOtherRung` (streaming_mcdpsk_decode.cpp), the
constellation loop taken out of `retryMcDpskFirstFrameConstellation`: the first codeword at the
configured rung, then at every other rung of `kMcDpskRungModulations`; on a header the waveform stays
at that rung, else the configured demodulation is restored as before. The control stage
(`decodeCurrentFrame`, staged slice) and the full-span path call it before the 16-FSK look-ahead. What
was left of the retry is the lost-frame judgment, renamed `mcDpskFirstFrameLostWithData`. A rung whose 1-codeword frame is longer
than the slice (16-FSK, or DBPSK under a DQPSK receiver) fails `processWaveformForCodewords` and is
found at a later stage, as before. Cost on a data burst: up to three 1-codeword demodulations and
LDPC decodes at the control stage.

**Verified:** `StreamingMCDPSK` PASS with 2.5 s of audio after the frame (`TURN_REQUEST at DQPSK at a
DBPSK receiver` and `at a 16-FSK-F receiver`, recorded rung DQPSK); the old decoder loses the DBPSK
case at 2.5 s. Replay corpus IDENTICAL against 8177bf73 (no corpus bundle carries a control frame at
another rung; in 74 recent GUI gate runs the only rung-mismatched first frame was a data frame, so the
gain is on TNC short-message turns).

## 2026-12-04: the default is the only path for 12 proven features (13 A/B switches deleted)

**Why:** operator decision (2026-12-04): defaults are the only path. The rig-A/B baselines went this
morning (R15-R19, R23); these are the remaining A/B / experiment switches of default-on features whose
default path is what ships. Zero behaviour change under the defaults.

**Deleted (each feature now unconditional; the getenv, the off/experiment branches and the helpers only
they reached):**
- `ULTRA_WIENER_SMOOTHING` - two-sided Wiener pilot interpolation is the only time estimator
  (`prefillWienerPilots`); the causal path's 6-observation history cap (`kWienerMaxHistoryPerCarrier`),
  `ofdm_wiener::wienerSmoothingEnabled` and `setWienerSmoothingForTesting` gone.
- `ULTRA_WIENER_DOPPLER_EST` - the per-frame Doppler prior always runs in the pre-pass;
  `wienerDopplerEstimateEnabled` and `setWienerDopplerEstimateForTesting` gone.
  (`src/ofdm/wiener_smoothing.hpp` now holds the two features' documentation and
  `kWienerDopplerEstimateMargin`.)
- `ULTRA_HERR_LLR_K` - the eps_H LLR term always applies; k is the named constant `kHerrLlrK = 1.0f`
  (`channel_equalizer_equalize.cpp`, the measured optimum of the 0.5/1.0/2.0 k-tune).
- `ULTRA_LLR_MEASURED_NV` - the measured total-error LLR noise always runs (end of `equalize()`).
- `ULTRA_MCDPSK_DATA_COMBINE` - `McDpskDataCombiner::enabled` gone; failed compact MC-DPSK DATA frames
  are always combined.
- `ULTRA_NARROW_CHIRPLESS` - 500 Hz warm groups go chirp-less like wideband ones and the 500 Hz receiver
  always runs the structure detector; `sync::narrowStructureAcquisitionEnabled` gone.
- `ULTRA_NARROW_DESC_SKIP` - descriptor-less steady 500 Hz bursts apply whenever their (receiver-
  reported) gate holds; `sync::narrowDescriptorSkipEnabled` gone.
- `ULTRA_NARROW_PEAK_CONTROL` - `peak_control::narrowbandEnabled` gone; OFDM_NARROW bursts and single
  frames get the per-rung clip whenever `ULTRA_PEAK_CONTROL` is on (`applyOfdmPeakControl` checks it).
- `ULTRA_NARROW_RATE_ADAPT` - `connection_policy::narrowRateAdaptationEnabled` gone;
  `Connection::ofdmRateLadderActive` is every OFDM mode.
- `ULTRA_NARROW_RUNG_CAP` - the A/B override of the 500 Hz ceiling (`narrowRungCapOverride`) gone;
  `narrowRungCap(steady)` is pure.
- `ULTRA_RATE_EVM` - the CLIMB is the only EVM rate mode. Gone: `EvmRateMode`, `evmRateSelectionMode`,
  `evmRateSelectionEnabled`, the two test overrides, the `=1` FULL branch in `updateRxAuthorityCommand`
  (and its remaining-transfer computation), `EvmRateSelector::expectedTimeToDeliver`, the time-to-finish
  objective of `EvmRateSelector::best` (its `remaining_bytes` parameter; `best` stays - hold-must-pay's
  lower-rung pick) and `LatentRateController::RungGeometry::frame_airtime_s` (read only by it).
  BUG-EVM-FULL-CHASES-WINDOW closed with it.
- `ULTRA_WAVEFORM_FOLLOW` - dual-listen follow always: `connection_policy::waveformFollowEnabled`,
  `Connection::waveform_follow_enabled_`, `ModemEngine::dual_listen_enabled_` gone
  (`Connection::waveformFollowActive` still gates it per QSO: operator pin, `ULTRA_LOCK_RATE`, forced
  profile).
- `ULTRA_FAST_HANDSHAKE` - auto is the only behaviour (`ModemEngine::fastHandshakeForFirstConnect`:
  PONG >= 6 dB); `handshake_mfsk::fastHandshakeMode` and its `0` off / `2` always modes gone. Nothing in
  the GUI or TNC exposed it.

**Kept (candidates examined, not deleted):**
- `ULTRA_CHEST_NOISE_SCALE` - default OFF (an experiment, not an off switch of a default-on feature): it
  documents a real 3.01 dB decode-path noise-scale inconsistency measured as a wash; deleting it is a
  separate decision.
- `ULTRA_MCDPSK_WINDOW_CAP` - a diagnostic cap on the MC-DPSK window (unset = no-op, the map's FORCE/DIAG
  class, like `ULTRA_FORCE_*`), not a switch of a feature.
- Untouched as instructed: operator/rig settings, `ULTRA_PEAK_CONTROL` / `ULTRA_PAPR_SNR_CORRECTION`
  (bench switches), `ULTRA_RX_BLANKER`, `ULTRA_SOFTWARE_ALC`, simulator and diagnostic knobs.

**Tests:** WienerSmoothing rewritten for the default path (frames decode on ITU Poor / Moderate 30 dB
QPSK R1/2 and AWGN 20 dB 16QAM R2/3, counting decoded frames; its on/off EVM comparisons had no off arm
left - the measured gains stay in `wiener_smoothing.hpp`). EvmRateSelector: the FULL-only time-to-finish
case deleted. WaveformFollow: the knob-off case and 32 knob pins deleted. DualListenEngine: the
single-decoder control arm deleted. FastHandshake no longer sets the knob. No gate script, tool or CTest
`ENVIRONMENT` set any of the deleted knobs.

**Docs:** MODEM_INFRASTRUCTURE_MAP §1/§4 rows, §6/§7 knob rows (REMOVED), §8; REMOVAL_BACKLOG DONE
section + completed row (R14 / R19 KEEP notes); CLAUDE.md; INVARIANTS.md; the follow / dual-listen /
EVM design docs' knob lines; KNOWN_BUGS BUG-EVM-FULL-CHASES-WINDOW.

**Verify:** build clean (no new warnings); `ctest --test-dir build -j3 -E
"TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"` 129/129 passed; replay corpus
(`tools/replay_corpus.sh`, 15 cases / 30 bundles, base 8177bf73 vs this change): IDENTICAL.

## 2026-12-04: the ConnectFrame DISCONNECT and its OFDM total_cw patch deleted; carrier masking evaluated, not pursued

- `ConnectFrame::makeDisconnect` (a 44-byte DISCONNECT) had no caller outside test_protocol.cpp; every
  DISCONNECT is a 20-byte `ControlFrame`. The OFDM encoder's ConnectFrame total_cw patch (a control-type
  frame larger than 20 bytes) could only be reached by it. Both deleted; the OFDM control path is now
  exactly one-codeword 20-byte control frames.
- Carrier masking behind an SSB filter (receiver tells the sender which carriers are dead): measured as
  an upper bound with a hand-set mask on both GUI stations (test-only patch, not committed): the live
  carriers read +0.6..0.8 dB (the dead carriers' power redistributed on the peak-limited TX), and the
  transfers ran at the same rung and time (300-2700 Hz AWGN 15 / Good 15, FT-891 shape AWGN 15). ~0.7 dB
  is worth ~3-5 % behind narrow filters and nothing behind wide ones; with the per-carrier rate selection
  recovering most of the filter loss it does not pay for a wire-protocol change. The encoder/decoder/
  waveform `setCarrierMask` plumbing stays (tested, no production caller).

## 2026-12-04: StopAndWaitARQ and the dead multi-codeword OFDM LDPC decode deleted (operator simplification)

**Broken (dead code, no behaviour):**
- `StopAndWaitARQ` (`src/protocol/arq.{hpp,cpp}`) was reachable only through `createARQController`
  (`arq_interface.cpp`), whose only callers were CTests (`StopWaitARQ`, one `SelectiveRepeatARQ` case).
  `Connection` holds `SelectiveRepeatARQ arq_` by value, and nothing called through the `IARQController`
  interface polymorphically; SelectiveRepeatARQ was its only other implementation.
- `StreamingDecoder::decodeFrame` Step 3 decoded a 2..16-codeword LDPC frame one codeword at a time after
  CW0 at the session rate named the count in a v2 header; the raw CW0 LDPC peek at the session rate in
  `decodeCurrentFrame` sized such a frame ("OFDM fixed CW0"); Step 1 handed that count to the turbo
  decode (`probed_fixed_cw_count`); the small-frame recovery re-sliced a 2..3-codeword one
  ("smallframe-exact"). No OFDM sender emits a multi-codeword LDPC frame: `encodeFrameBytes` LDPC-encodes
  only `isControlFrame` types, all 20-byte `ControlFrame`s = one R1/4 codeword (DISCONNECT included:
  `ControlFrame::makeDisconnect` at both production sites; the 36-byte `ConnectFrame::makeDisconnect` is
  called only by `test_protocol.cpp`), and every other frame - DATA, pad frames, `ultra ptx` DATA, the
  CONNECT family should one leave on OFDM - is ONE turbo codeword, whose first 648 bits are
  no LDPC codeword. And `parseHeader` reads every control type as 1 codeword with its CRC at bytes 18-19,
  so only a NON-control LDPC v2 header ever reached Step 3.

**Changed:**
- `src/protocol/arq.{hpp,cpp}`, `src/protocol/arq_interface.{hpp,cpp}`, `tests/test_stop_wait_arq.cpp`
  deleted (`ARQMode`, `arqModeToString`, `createARQController`, `IARQController`, the `ARQController`
  alias; CTest `StopWaitARQ`). `ARQConfig` / `ARQStats` moved unchanged into `selective_repeat_arq.hpp`;
  `SelectiveRepeatARQ` is a concrete class with its own callback types (no `override`, no `getMode`).
  `test_create_sr_arq` constructs it directly.
- `streaming_ofdm_decode.cpp`: Step 3 and `probed_fixed_cw_count` deleted; Step 2 (the turbo decode) is
  no longer nested under `try_frame_interleave` (always true by then). A CW0 that decodes with the magic
  returns as before: a 1-CW control frame succeeds; a header that fails returns with one codeword counted
  (what Step 3 returned for it); any other header returns failed ("no such OFDM frame"). The raw CW0
  peek's LDPC decode deleted (the LLR pre-empt and the escalation to the session's fixed frame stay); the
  small-frame recovery keeps its 1-CW control retry only.
- Docs: MODEM_INFRASTRUCTURE_MAP §3 row "Multi-codeword OFDM LDPC decode", §4 ARQ bullet, §7 item 5
  closed; REMOVAL_BACKLOG completed rows; COVERAGE_MAP ARQ row.

**CPU (the peek):** `DecoderProfile::ofdm_cw0_probe_decode` over the 30-bundle replay corpus (a
temporary, uncommitted dump in `ultra_replay`): 12 decodes / 4.9 ms before, 0 after - every one was the
peek; the other buckets' counts are unchanged (raw_cw0_probe_skipped 244 both). 4.9 ms of ~180 s of
replay CPU: the change is a deletion, not a speed-up (most connected frames are sized by the burst
descriptor or structure acquisition and never reach the peek).

**Verify:** build clean (no new warnings); `ctest -E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`
129/129 pass; `tools/replay_corpus.sh --compare /tmp/fp_dead3_before /tmp/fp_dead3_after` IDENTICAL.
Still on the TX side, unreachable (candidate): `ConnectFrame::makeDisconnect` and the OFDM encoder's
ConnectFrame `total_cw` patch (`streaming_encoder.cpp:1150-1172`).

## 2026-12-04: one table of the LDPC code's dimensions (no behaviour change)

The rate -> information-bits table existed four times (`ldpc_encoder.cpp` and `ldpc_decoder.cpp`
`getCodeParams`, `LDPCCodec::getInfoBitsForRate`, `frame_v2.hpp` `infoBlocksForRateBaseMatrix`), plus an
unread K / coded-bits column in the rate descriptors. Now `src/fec/ldpc_rate_blocks.hpp` `rateBlocks(rate)`
(base-matrix information / parity block columns, `kLiftingZ` = 27) is the only one; the encoder and
decoder read it through `ldpc_802_11n::codeParams`, the codec and the frame sizing directly; the dead
descriptor columns are deleted. Map §7 items 5 (done) and 6 (already single-source, marked). FrameV2
(frame sizing == codec k for every rate), full ctest, replay corpus IDENTICAL.

## 2026-12-04: the shared decision-directed tracker loses its 16QAM names (no behaviour change)

`dd_qam16_reliability_`, `dd_qam16_channel_var_`, `dd_qam16_measurement_var_`,
`dd_qam16_channel_observations_` -> `dd_*`, and the geometry-free constants `kQam16MinPosteriorOdds` (ln 9),
`kQam16FullPosteriorOdds` (ln 99), `kQam16DecisionChiSq95` -> `kDd*`: the tracker serves every coherent
constellation it runs for, and the name was the adaptivity tell CLAUDE.md warns about (BUG-8PSK-001). Map
§7 item 9. Replay corpus IDENTICAL.

## 2026-12-04: a climb the file's tail cannot fill goes part-way instead of holding

**Broken:** at a clean boundary the sender refuses a receiver-commanded climb whose target group would
outlast the file's tail (`authorityClimbHasSufficientPayload`: the latent price assumed a full target
group). It refused the whole command, even when a rung between the current one and the command filled a
whole group of its own. GUI, AWGN 15 dB behind an IF filter, 8 KB: 16QAM R2/3 commanded with 4.9 KB
left, the link held QPSK R2/3 to the end while the baseline's 8PSK R2/3 command passed (11 % slower).

**Changed:** `maybeObeyAuthorityCommand`: when the commanded rung fails the tail check, it climbs to the
highest enabled rung between the current one and the command that passes it (at least as reliable as the
command the receiver priced); with none, the hold is unchanged.

**Verify:** ConnectionAdaptive `test_authority_climb_prices_the_real_file_tail`: an 8PSK command over a
tail that fills a QPSK R3/4 group climbs to QPSK R3/4 by descriptor; a one-frame tail still holds (no
switch, no MODE_CHANGE, no dedup latch). 984/984.

## 2026-12-04: the rate controller judges each rung on the mutual information of every carrier (BUG-RATE-EVM-POOLED-ACROSS-CARRIERS)

**Broken:** one pooled EVM per frame (a harmonic-style mean over carriers) decided every rung. Behind a
radio's SSB filter the weak edge carriers dragged it down and the link ran 7-25 % slower than it could.

**Changed:**
- `src/ofdm/constellation_map.hpp`: the transmitter's constellations and labels, moved out of
  `modulator.cpp` (one definition).
- `src/ofdm/bicm_mi_compute.hpp`, `tools/gen_bicm_mi.cpp` -> `src/ofdm/bicm_mi_table.hpp` (GENERATED):
  BICM mutual information per coded bit of QPSK/8PSK/16/32/64QAM, -10..40 dB.
- `src/ofdm/effective_snr.hpp`: per-carrier decision-directed readings -> true SNR (dd_evm model) ->
  mean MI (erased cells 0) -> effective SNR per constellation.
- Equalizer: per-carrier S_dd/S_ee/S_de sums next to the pooled ones; `OFDMDemodulator::takeEffectiveEvm`
  -> `IWaveform::takeEffectiveEvm` -> `DecodeResult::eff_evm_db` -> group -> `ModemEngine` ->
  `Connection::setBurstFrameEvms(evm, eff)` -> `EvmRateSelector::observeGroup`.
- `EvmRateSelector::frameSuccessOn`: `miDecodeProbability(r, snr)` = logistic((I_m - R - gap_r)/0.012),
  gap_r measured per rung (`miCodeGapBits`); the pooled path stays as the fallback.
- `measure_ack_fer`: `--frame-log` logs burst groups (pooled + effective per frame with the group
  outcome); `--rx-filter LOW-HIGH` (OTASim's RxBandpassChannelModel on the receive side).

**Verify:** `EffectiveSnr` (table vs fresh computation, flat-channel identity, dead/erased carriers),
`EvmRateSelector` (thresholds vs measured AWGN within 0.3 dB; 15 of 59 carriers erased: 64QAM R3/4 fails,
16QAM R2/3 holds); full ctest; replay corpus IDENTICAL (decoding untouched); GUI A/B (KNOWN_BUGS).

## 2026-12-04: MC-DPSK control frames go out byte-identical (TURNOVER / TURN_REQUEST / FILE_CANCEL)

**Broken:** the MC-DPSK encoder kept a v2 DATA chain's total_cw patch (rewrite byte 12 + the CRCs) for
any 20-byte frame not on a hand-written control list (types 0x10-0x21, 0x40). The list missed TURNOVER,
TURN_REQUEST and FILE_CANCEL, so their payload bytes 0 and 3-4 were rewritten (CRC recomputed, so they
still decoded). No DATA frame reaches that code any more (refused or compact above it); its only effect
was this, and any payload those frames carry later would have been silently corrupted.

**Changed:** the patch is deleted; a 20-byte frame there is a control frame (`v2::isControlFrame`) and is
encoded as-is. On-air bytes of the three frame types change (receivers read none of them).

**Verify:** StreamingMCDPSK `runControlFrameConstellationRetry` now requires the TURN_REQUEST to arrive
byte-identical (fails on the old encoder: "lost").

## 2026-12-04: the codeword-level repair path deleted; `ultra ptx -w mcdpsk` sends at a session rung

Operator-requested simplification, zero change for real sessions.

**What it was:** an MC-DPSK DATA frame that missed the compact layout (INV-MCDPSK-FRAME-001) went on
the air as a v2 DATA codeword chain (a 17-byte header codeword, `0xD5`-marked continuation codewords,
decoded codeword by codeword). Around it grew a repair path: the receiver kept partial RX slots of the
codewords it decoded and sent codeword NACKs (a nonzero `NackPayload` bitmap), the sender answered
with `DATA_REPAIR` (type 0x34: the missing info codewords) and held its full-frame resend behind a
repair guard. Its producers were gone: callsign hashes of 0 (fixed by 13865f3a, INV-ADDR-HASH-001) and
`ultra ptx MSG -w mcdpsk` without `-m` (a v2 chain outside any session; CliLoopback `mcdpsk_data`
decoded it through the v2 multi-codeword path). Re-checked against the code: every DATA chunk is cut at
`Connection::currentDataPayloadCapacity` (messages, fragments, file chunks; re-cut on reconfiguration);
`applyDataMode` aborts the ARQ on any rate / codeword change and keeps in-flight frames only on a
modulation-only change at equal capacity; a crossing keeps them only with rate and codewords unchanged,
where the MC-DPSK compact capacity is >= the OFDM one (3 codewords R1/4: 52 / 52 bytes, 4: 73 / 72); no
DATA before CONNECTED, and the session addresses are set on CONNECTED entry. The partial delivery was
dead upstream anyway: `ModemEngine` delivers only `result.success` frames, and
`ProtocolEngine::onMCDPSKPartialFrame` had no caller.

**Changed:**
- CLI: `ultra ptx MSG -w mcdpsk` without `-m` sends the compact frame at `LadderRungId::ROBUST`
  (DQPSK R1/4, 8 carriers x 1024 samples, 4 codewords), session addresses from `-s`/`-d` like the `-m`
  path. ROBUST is the rung a session's MC-DPSK data starts on when the connect pick has no
  rate-selection SNR (`Connection::handleConnect`), the top MC-DPSK rung, and the DQPSK constellation
  the old sessionless frame used. `prx` decodes MC-DPSK DATA only with `-s`/`-d` (usage updated);
  `ptx` exits 1 when the modem sends nothing. `ping`, `connect`, `connect-fsk`, `disconnect` unchanged.
- Encoder (`StreamingEncoder::encodeFrameBytes`): MC-DPSK DATA outside a session, or larger than the
  compact frame, is REFUSED (ERROR log, empty encode); a session OFDM DATA frame that does not fit the
  compact layout is refused (it went out in the v2 layout, 8 bytes less room, tail truncated); any
  OFDM DATA larger than the v2 layout is refused instead of truncated. `encodeFrame` /
  `encodeFrameLight` now return no samples for a refused frame (they keyed a bare preamble before) and
  `encodeBurstLight` drops an OFDM burst that holds one (as the MC-DPSK burst already did); ModemEngine
  logs and sends nothing. Outside a session OFDM DATA keeps the v2 layout: burst pad frames use it in
  every session, and `ultra ptx -w ofdm` and `measure_ack_fer` send it.
- Deleted on both ends: `DATA_REPAIR` (0x34 stays RESERVED, `isDataFrame` = 0x30..0x33),
  `v2::DataRepairFrame`, `encodeInfoCodewordsWithLDPC`, `v2::PartialFrameCodewords`,
  `SelectiveRepeatARQ::sendDataRepair` / `computeRepairGuardMs` / `suppressFullRetransmitForRepair`
  and the "suppressed while DATA_REPAIR in flight" paths, `TXSlot::info_codewords` and its four repair
  fields, `maybeSendCwNack` / `sendCwNack`, `handlePartialFrame` / `handleDataRepairFrame` /
  `tryCompletePartialRXSlot` / `clearPartialRXSlot` / `onPartialFrame`, the `RXSlot` partial fields and
  `PARTIAL_RX_TTL_MS`, `Connection` / `ProtocolEngine::onMCDPSKPartialFrame`, the ten repair/partial
  `ARQStats` counters, `DecodeResult::has_partial_codewords` / `partial_codewords` and every
  `deliver_partial*`, the MC-DPSK decoder's multi-codeword v2 DATA decode (`decodeMCDPSKFrameImpl`
  now decodes a one-codeword control frame or the handshake; a DATA or multi-codeword header is "no
  such MC-DPSK frame") and its non-compact burst continuation (`continueMCDPSKBurst`'s v2 half,
  `can_continue_mc_dpsk`, `mc_burst_pending_*`, `mc_burst_compact_`; every continuation is compact).
  A NACK resends the whole frame whatever its bitmap.
- Kept: frame-level NACK / SACK (`NackPayload` is the ACK's SACK bitmap), the tone ACK bitmap, MC-DPSK
  and OFDM compact DATA, one-codeword control frames, `tryFixedConnectFrame` (2-codeword CONNECT
  family), the FAST and 16-FSK handshake frames, `retryMcDpskFirstFrameConstellation`, the burst
  descriptor, `mcdpsk_data_combiner`, `SoftCombineBuffer`, frame-level selective repeat,
  `DataFrame` / `splitIntoCodewords` / `encodeFrameWithLDPC` (the compact frame's source bytes,
  control frames). `decodeFrame`'s Step 3 (OFDM sequential multi-codeword LDPC frames) is kept: no
  producer of a multi-codeword control frame was found (OFDM control frames are one codeword,
  `ConnectFrame::makeDisconnect` has no production caller) - a separate deletion candidate.
- The MC-DPSK encoder's total_cw patch is kept as is: no DATA reaches it now, but it still rewrites
  payload bytes 0 and 3-4 of a 20-byte TURNOVER / TURN_REQUEST / FILE_CANCEL (types 0x22-0x27 are not
  on its control list); their receivers read no payload. Kept for bit-identical frames on the air.
- Tools that sent sessionless MC-DPSK DATA now send the compact frame: `tools/lowsnr_floor` (compact
  only, `LOW_COMPACT` gone), `peak_control_measure` (MC-DPSK SNR section), `ota_simulator gen --frame
  DATA`.

**Tests:** `SelectiveRepeatARQ`: the two codeword-repair cases replaced by "NACK with a nonzero bitmap
resends the whole frame". `StreamingMCDPSK`: the v2 DATA loopbacks, the continuous burst and the
lost-frame report run on compact frames; the v2 constellation-change burst became a control-frame
case (`TURN_REQUEST at DQPSK at a DBPSK receiver` / `at a 16-FSK-F receiver`; with the retry disabled it
fails); new `runEncoderRefusesDataOutsideCompact`. `OfdmCompactFrame`: new
`testEncoderRefusesWhatDoesNotFit` (oversized session frame alone and in a burst, pad frame keeps the
v2 layout, sessionless over-v2 frame refused). `MCDPSKSnrCalibration` and `MCDPSKClockOffset` measure a
6-codeword compact frame (the same 6 x 648 air bits as the 96-byte v2 chain); calibration within its
bounds (AWGN data-aided 0-25 dB within 0.5 dB); the clock-offset gate holds, but with the turbo frame
tracking OFF now also decodes at +-1500 ppm (the report-only rows no longer separate ON from OFF).
`CliLoopback` `mcdpsk_data`: `ptx` without `-m`, `prx -s/-d`, expects "MC-DPSK DQPSK DATA" (fails on the
base binary: it decoded the sessionless v2 chain on the unaddressed receiver). The refusal checks fail
against the old fallbacks (gates temporarily restored to v2 chain / v2 layout / truncation).

**Verify:** `cmake --build build -j3` (no new warnings);
`ctest --test-dir build -j3 -E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`:
129/129 passed; `tools/replay_corpus.sh` before/after (30 bundles): IDENTICAL.

## 2026-12-04: DescriptorKnownBits given statistical power (Linux CI failure)

The test required the pinned-bit descriptor decode to recover >= 3 more of 24 descriptors at AWGN 2 dB
than the plain decode. After the unified LLR model (394acf41) strengthened the plain decode the margin
was one descriptor: macOS +3 (pass), Linux CI +2 (fail; libm moves a trial). Now 60 trials (measured
plain 9, pinned 19) and >= +4, two binomial sd under the measured rescue rate. No code change.

## 2026-12-04: no callsign hashes to a reserved address (BUG-CALLSIGN-HASH-RESERVED)

**Broken:** the 24-bit callsign hash put real-format callsigns on 0 (KM0FBW, AD4GTG, ...: read as "no
session" by the compact-frame gates and the combiners, so those sessions ran on v2 codeword chains, and
OFDM file chunks cut at the compact capacity could not be carried) and on 0xFFFFFF (FP6AVM, ...: the
broadcast address).

**Changed:** `v2::hashCallsign` gives a reserved result one more DJB2 round
(`v2::isAssignableCallsignHash`, `kNoAddressHash`, `kBroadcastHash`; INV-ADDR-HASH-001). Other callsigns
are unchanged; the twelve affected ones are not compatible with older builds.

**Verify:** FrameV2 test (fails without the fix); `ultra ptx -s KM0FBW` sends the compact frame, `ultra
prx` decodes it.

## 2026-12-04: six never-read Connection members and an unused decoder helper deleted

`burst_file_payload_`, `burst_file_cursor_`, `burst_pending_advance_`, `burst_chunk_seq_` (the old
chunk-at-rate file cursor of `startBurstFileTransfer`, itself long gone), `burst_metadata_queue_`,
`burst_pending_metadata_consumed_` (connection.hpp: declared, never read or written), and
`isFixedFrameCwCount` in streaming_decoder.cpp (its twin in streaming_ofdm_decode.cpp is the live one).
Found by the single-block removal. Build + ctest.

## 2026-12-04: BUG-BURST-BUDGET-COUNTS-ABSENT-CHIRP closed without a change (measured)

Charging the warm descriptor's absent 1.2 s chirp out of the sender's group size and round timing was
A/B'd on the GUI gate in two forms (size + timing: 19 pairs, even at mid SNR, slower at Good 5 dB; timing
only: 5 pairs, slower at Good 5 / Moderate 20). 1.6 % of 5996 acknowledged rounds in the retained gate
logs were acknowledged in the deadline's last 1.2 s: the phantom chirp covers the low-SNR tone ACK's
airtime, and the receiver's ACK cap models the sender's deadline with it. Both forms rejected; details in
KNOWN_BUGS.

## 2026-12-04 — files always go in burst groups (the single OFDM block route deleted)

Operator-requested simplification: burst groups are THE wideband OFDM file method. A second route sent
a small file (FILE_BLOCK payload <= 2300 bytes) as ONE variable-length v2 DATA frame when the link was
near AWGN (fading index < 0.15, selection SNR >= 25 dB) and the CURRENT data rate was R2/3 or above.
Every session's first coherent group runs QPSK R1/2, so in practice only a second small file in a
session reached it, and no GUI gate log ever printed "Sending file as single OFDM block": it was
untested. It also carried a latent mismatch: a block of 16 or fewer codewords went on the compact
turbo path at its own codeword count (`tx_data[12]`), while the receiver decodes a frame at the
session's / descriptor's count. Deleting the route removes that hazard.

**What changed.**
- TX: `shouldUseSingleOFDMFileBlock` / `kOFDMFileBlockPayloadLimit` and their branch in
  `Connection::startFileTransferNow` (`connection_data.cpp`): every file now goes FILE_START + FILE_DATA
  through `sendNextFileChunk()` (logged "Sending file in burst groups"). Deleted with it:
  `FileTransferController::getSingleBlockPayload` / `buildSingleBlockPayload`,
  `SelectiveRepeatARQ::sendVariableDataWithFlags` (its only caller), and - now senderless - the
  encoder's `tx_data[12] > kMaxFixedFrameCodewords` LDPC branch (`StreamingEncoder::encodeFrameBytes`).
- RX (senderless now): `FileTransferController::processFileBlock` and `FILE_BLOCK_FIXED_OVERHEAD`
  (`PayloadType::FILE_BLOCK` 0x03 stays as a reserved value; `processPayload` returns false for it, so a
  0x03-led payload is dropped as an unknown message discriminator, as any foreign byte is); in
  `decodeCurrentFrame` the raw CW0 peek's "variable" branch (a valid DATA header past 16 codewords) and
  the partial-header wait after `decodeFrame`; in `decodeFrame` a CW0 header declaring a codeword count
  no frame has (0, or past 16) now returns a failed decode instead of entering the sequential LDPC step
  (with 0 that step indexed an empty vector).
- `Connection::PhysicalDataRoundTiming::variable_frames` and the `variable=` field of the "Finalized
  DATA round" log (always 0 now); stale comments (`wideOFDMFrameTimingForCodewords`, the decode-wait
  timeout, `burst_metadata_queue_`, `PendingTxChunk::metadata`).

**Kept (caller evidence).** The CW0 peek's fixed-count branch and `decodeFrame` Step 3 for 2..16-codeword
LDPC frames (multi-CW LDPC control frames, e.g. the ConnectFrame family, whose header `parseHeader` reads
for its codeword count; the previous change found Step 3 still serves them); `DataFrame::makeData`,
`SelectiveRepeatARQ::sendDataWithTypeAndFlags`, `TXSlot::info_codewords` and DATA_REPAIR (the MC-DPSK
sender: `Connection::sendArqPayloadFrame(..., fixed_frame=false)` and `sendNextFileChunk`'s MC-DPSK
arm); `encodeFrameWithLDPC` (control frames, MC-DPSK); `wideOFDMFrameTimingForCodewords` /
`wideOFDMWireFrameSamplesForCodewords` keep their 1..255 range (they time a frame's own header);
`isNearAwgnOFDM` (window sizing, `connection_arq.cpp`, `connection_policy.hpp`).

**Behaviour.** A small file at >= 25 dB near AWGN with the data rate at R2/3 or above now goes in burst
groups of session-geometry frames, like every other file. Nothing else: no other sender produced a
DATA frame past 16 codewords (`ultra ptx` builds OFDM DATA with `makeFixedDataFrame`), and the receive
paths deleted were reachable only by such frames.

**Tests.** New `ConnectionAdaptive` check `test_small_near_awgn_file_goes_in_burst_groups`: a 64-byte and
a 2048-byte incompressible file, data rate R2/3 and R3/4, QPSK, fading 0, 30 dB (the fixture asserts
`isNearAwgnOFDM`) - the file must leave through the burst-transmit callback, no DATA frame on the
standalone callback, every DATA frame at the session's codeword count, the first one FILE_START. On the
base (3364c8ea) it fails all four cases (8 checks: the file left as one standalone frame, no burst).
Deleted: `test_variable_cw_single_frame_uses_advertised_physical_geometry` (ConnectionAdaptive; the
fixed-frame singleton/round timing stays covered by the one-frame repair and N5/N8 tests),
`test_single_block_payload_round_trip` (FileTransferController). Rewritten: the late-duplicate part of
`test_late_frames_of_a_finished_transfer_never_reach_the_next` (a small file resent whole as FILE_START
+ FILE_DATA instead of a resent FILE_BLOCK), the MC-DPSK singleton of
`test_mcdpsk_data_arms_one_waveform_specific_monitor_per_physical_turn` (the MC-DPSK sender,
`sendDataWithFlags`), `test_data_flags_preserve_version_bit` (SelectiveRepeat: the two remaining senders).

**Verification.** Build clean, no new warnings. `ctest --test-dir build -j3 -E
"TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`: 129/129 passed (ConnectionAdaptive
979/979 with every check run). Replay corpus (`tools/replay_corpus.sh`, 15 cases / 30 bundles, base
3364c8ea vs this change): IDENTICAL, every bundle decodes to the same frame sequence (the corpus has no
single-block send). Not gate-run: the change only removes a route no gate run took.

---

## 2026-12-04: stale references to the deleted rig-A/B knobs corrected (docs and comments only)

The map's `ULTRA_OFDM_FLOOR_GOOD_DB` / `ULTRA_OFDM_FLOOR_AWGN_DB` rows gave their defaults as 5 / 2.5 dB
"via `ULTRA_FAST`" (8 with `ULTRA_FAST=0`); the code's defaults are 2.0 / 0.5 dB and `ULTRA_FAST` was
deleted this morning (R19). The structure-acquisition and `ULTRA_RATE_EVM` rows still described
`ULTRA_BURST_ACQ` / `ULTRA_FAST` as live switches. Fixed there, and in the source and test comments that
still named `ULTRA_FAST`, `ULTRA_BURST_ACQ=structure` or the old floors (latent_rate_controller.hpp,
evm_rate_selector.hpp, waveform_selection.hpp, connection_policy.hpp, the structure-detector headers,
test_connection_policy.cpp, test_waveform_policy.cpp and three test headers). No code change.

## 2026-12-04 — the iterative channel estimator (`ULTRA_ITERATIVE_CHEST`) and dead decode paths deleted

Operator decision (remove the rig-A/B baselines). `ULTRA_ITERATIVE_CHEST` (default off since 2026-07-29,
a measured null) re-encoded a verified OFDM data frame, re-modulated it to X and carried `H = Y/X` into
the next frame's Wiener history. It was also broken on today's frames: it re-encoded the rebuilt v2
bytes as the reference symbols, while a session's data frames go out in the compact layout (8-byte
header, session-seeded CRC), so the reference never matched the air.

**What changed.**
- Deleted: `src/ofdm/iterative_chest.hpp`; the decoder hooks (`streaming_burst_interleave.cpp`: the
  per-frame arm/origin/carry block, the post-decode ingest, the two `setDataAidedFeedbackEnabled(false)`
  group resets; `streaming_decoder.cpp`: the reset-time one; `streaming_ofdm_decode.cpp`: the
  verified-frame re-encode), `DecodeResult::data_aided_air_bytes`,
  `StreamingDecoder::data_aided_chest_enabled_`; the five `IWaveform` virtuals
  (`setDataAidedFeedbackEnabled`, `setChannelHistoryFrameOrigin`, `armChannelHistoryCarry`,
  `clearChannelHistory`, `ingestDataAidedFrame`), their `OFDMChirpWaveform` overrides and state, and
  `OFDMChirpWaveform::remodulateDataCarrierSymbols`; the matching `OFDMDemodulator` API
  (`include/ultra/ofdm.hpp`, incl. `ingestDataAidedGrid`); in `OFDMDemodulator::Impl` the receive-grid
  retention (`da_rx_grid_`, `da_logical_`, `da_grid_origin_`, `da_pending_origin_`, `da_noise_norm_`,
  `da_lts_phase_slope_`, `data_aided_enabled_`), `ingestDataAidedGrid`, `rereferenceCarriedHistoryPhase`
  and the flat-storage-domain branches.
- Folded to their knob-off constants (every write on the default path set them so, see Kept):
  `wiener_symbol_base_` (0), `wiener_history_flat_` (false), `wiener_carry_armed_` (false). The Wiener
  time axis is the frame-relative data-symbol index (the LTS seeds it at -1), the history is stored
  sloped and de-sloped by the frequency stage, and it is reset every frame (`processPresynced`, the LTS
  seed) - what the knob-off path always did.
- `setFixedFrameHeaderDiscovery` (no caller since 2026-11-10): the `StreamingDecoder` setter and member,
  the `ModemEngine` pass-through, and the rate/codeword reprocess in `decodeCurrentFrame` it enabled.
- Profiler: `DecoderProfile::cw0_peek_1cw`, `low_llr_1cw_skipped_cw0_peek`, `llr_dist_cw0_peek`
  (declared and reset, never written or read).

**Kept.**
- The two-sided Wiener smoothing (`prefillWienerPilots`, 2026-12-03) and what it needs:
  `resetWienerPilotHistory`, `addWienerPilotObservation` with its one-observation-per-(carrier, symbol)
  replacement, `seedWienerPilotHistoryFromCurrentChannel`, the per-frame history reset. The smoothing
  READ the three folded members - `wiener_symbol_base_ + s` as its time stamp, `wiener_history_flat_` in
  its early-return guard - but only ever at their constants: `processPresynced` set the base to 0 on
  every pass without the knob, `wiener_history_flat_` was written only by
  `setDataAidedFeedbackEnabled(true)`, the carry only by `armChannelHistoryCarry(true)` with the knob on.
  `setChannelHistoryFrameOrigin` stored an origin that only a knob-on pass consumed (`da_pass`), so the
  smoothing's time axis never depended on it.
- `signedBinForLogicalCarrier()` (backlog KEEP): it now computes the frequency stage's de-slope bin in
  `estimateWienerChannel`, its open-coded twin (identical arithmetic; the loop bounds the index).
- `CodewordStatus::usedAnyPerturbation()` (backlog KEEP).
- CTest `IterativeChestRemod` (`tests/test_iterative_chest_remod.cpp`): the encode -> decode -> re-encode
  -> re-modulate round trip over the family (144 cases) and its negative control, a standing TX/RX
  mapping guard. The re-modulation is a test-local helper (`modulate()` +
  `getLastDataCarrierSymbolsForTesting()`, what `remodulateDataCarrierSymbols` did minus the genie-capture
  suppression a test does not need). The knob case and the "inert until enabled" case deleted.
- `ULTRA_GENIE_DATA_AIDED` and the genie TX capture: a diagnostic oracle `measure_ack_fer` and
  `peak_control_measure` drive on their own, not part of the estimator (its only coupling, the capture
  suppression inside `remodulateDataCarrierSymbols`, went with it). The noiseless-symbol-oracle warning
  that lived in `iterative_chest.hpp` moved into `genie_tx_capture.hpp`; `genie_true_h.hpp` has the proof.
- The variable-codeword OFDM block path - the encoder's `tx_data[12] > kMaxFixedFrameCodewords` branch,
  the receiver's raw CW0 "variable" peek and partial-header wait, `decodeFrame`'s legacy multi-CW step.
  NOT dead: `Connection::startFileTransferNow` sends a file whose FILE_BLOCK payload fits 2300 bytes as
  one variable-CW v2 DataFrame (`SelectiveRepeatARQ::sendVariableDataWithFlags`, `total_cw =
  DataFrame::calculateCodewords`) when `shouldUseSingleOFDMFileBlock` holds (fading index < 0.15,
  selection SNR >= 25 dB, rate >= R2/3); past ~815 payload bytes at R2/3 that is more than 16 codewords.
  Map §3 gained a row for it.

**Behaviour.** None under the defaults: every deleted branch was knob-on only or uncalled, and the
folded members were constants on the default path.

**Verification.** Build clean, no new warnings. `ctest --test-dir build -j3 -E
"TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`: 129/129 passed (IterativeChestRemod
144 cases + the negative control). Replay corpus (`tools/replay_corpus.sh`, 15 cases / 30 bundles,
base db8f0d37 vs this change): IDENTICAL, every bundle decodes to the same frame sequence.
`measure_ack_fer --config burst_chunk --seed 11 --n 24 --rate r2_3`, same CSV line before and after:
8PSK Good 16 dB `16,burst_chunk,good,qam8,r2_3,8,11,24,192,163,19,0`; QPSK AWGN 4 dB
`4,burst_chunk,awgn,qpsk,r2_3,8,11,24,192,191,23,0`.

## 2026-12-04: a peer's data mode outside the protocol's modes is a malformed frame

**Broken:** MODE_CHANGE, the burst descriptor and CONNECT/CONNECT_ACK cast their modulation and
code-rate bytes straight into the enums. A peer bug or another build naming R1/3, R7/8 or an
undefined constellation (9) got a mode the codec and modulator size by their defaults (one bit per
symbol, an R1/2-sized codeword): the receiver reconfigured and decoded something the sender never
sent. A hand-edited settings.ini `forced_code_rate=1` (R1/3) went onto the wire in every CONNECT.

**Changed:** `v2::isWireModulation` / `isWireDataMode` (frame_v2.hpp, next to
`isImplementedCodeRate`): a defined constellation and a rate with a code. `ControlFrame::deserialize`
refuses a MODE_CHANGE or BURST_HEADER outside it, `ConnectFrame::deserialize` a profile that is
neither AUTO nor one (`isRequestableModulation` / `isRequestableCodeRate`), like a CRC failure, so
no reader sees the value. `Connection::setForcedModulation` / `setForcedCodeRate` (GUI settings,
TNC) turn a value with no mode into AUTO with a warning.

**Verify:** FrameV2 `a data mode outside the protocol's modes is a malformed frame` (fails with the
deserialize checks removed: "MODE_CHANGE with R1/3 accepted"); full ctest; replay corpus IDENTICAL
(no frame production sends is refused).

## 2026-12-04 — R23: turbo is the only OFDM data-frame FEC (the LDPC data-frame baseline `ULTRA_DATA_FEC=ldpc` deleted); BUG-R13-FRAME-SIZE-VS-CODEC fixed

Operator decision (remove the rig-A/B baselines). Turbo data frames were the default since 2026-11-09;
the LDPC data frame (N independent 648-bit LDPC codewords, frame- and channel-interleaved) was the
other arm of `ULTRA_DATA_FEC`.

**What changed.**
- `frame_v2`: `DataFrameFec` / `ofdmDataFrameFec()` and `ofdmCompactDataFrameEnabled()` deleted; inside a
  session the compact layout is unconditional and `ofdmSessionPayloadCapacity` is its capacity
  (cw x info bytes - 8). `encodeFixedFrame` / `decodeFixedFrame` (the LDPC fixed frame, still the MC-DPSK
  CONNECT family and the 16-FSK handshake frame) lose the channel-interleave and HARQ parameters and
  their bool / 2-argument overloads (`(frame, rate, cw)` only). `decodeFixedFrame`'s per-codeword chase
  combining - fresh-only rescue, all-fresh counterfactual, `ULTRA_HARQ_SHADOW_FRESH`, the shadow decoder
  cache, its HARQ debug copy - is gone (only the OFDM LDPC data path passed a buffer); the frame-CRC
  false-positive recovery stays.
- Encoder (`streaming_encoder`): the OFDM DATA frame is always one turbo codeword; `loneDataFrameRate`
  no longer asks for the FEC. Deleted: `use_channel_interleave_`, `use_frame_interleave_`,
  `channel_interleaver_`, `updateInterleaver()` (it built an interleaver nothing used), the
  `EncoderConfig` interleave fields.
- Decoder (`streaming_ofdm_decode.cpp` `decodeFrame`): the fixed-frame decode is the turbo one (and its
  whole-frame chase); the per-codeword LDPC branch, its CW0-peek HARQ key, the LDPC CW0-header CW-count
  discovery (behind the uncalled `setFixedFrameHeaderDiscovery`) and the LDPC re-encode for the
  data-aided estimator are gone. `use_channel_interleave_`, `FrameDecoder::interleaver_` and its six
  rebuild sites, `rebuildFrameDecoderInterleaver`, `DecoderConfig`'s interleave fields deleted. The
  `ChannelInterleaver` class (its only users were these) deleted from `ultra/fec.hpp`.
- Profiler: the `harq_*` counters/phases of `DecoderProfile` (written only by the deleted code), the
  per-group `[HARQ] keys` log line and `SingleCWCallSite::Cw0Peek` with its histogram (its two callers
  were the deleted LDPC CW0 peeks) deleted. `ofdm_frame::decodeStatus` now samples
  `decode_fixed_frame_total` (one sample per OFDM data-frame decode, as `decodeFixedFrame` counts LDPC
  fixed frames; the bucket had read 0 for every turbo frame).
- `SoftCombineBuffer::Key` / `HarqKeyInputs` lose `channel_interleave` (always 0 since turbo).
- Rate tables: `CoherentRung::turbo_only` and `coherentRungUsableWithDataFec` deleted (every row is
  usable); `evmDecodeThresholdLdpcDb` deleted, the turbo table is `evmDecodeThresholdDb`
  (`evmDecodeThresholdTurboDb` callers in `test_peak_control` / `tools/peak_control_measure` renamed).
- BUG-R13-FRAME-SIZE-VS-CODEC: `v2::getInfoBitsForRate` = `infoBlocksForRateBaseMatrix(rate) x 27`, the
  codec's k for every `CodeRate` value (R1/3 was a 216-bit entry for a codec that builds 324; R1/3, R7/8
  and AUTO now get the codec's own R1/2-sized fallback - not 0: a peer-declared rate reaches
  `splitIntoCodewords`, which writes a codeword header into a buffer of that size);
  `ldpcInfoBytesPerCodeword` (identical since) deleted; `v2::isImplementedCodeRate` (the five 802.11n
  rates); `ULTRA_FORCE_DATA_RATE` accepts only those (R1_3 is malformed); `sameGridLowerRates` drops R1/3.
  `getFixedFramePayloadCapacity` no longer underflows below 19 info bytes (none of the five rates did).

**Kept.** The LDPC fixed frame and FrameInterleaver (MC-DPSK CONNECT, 16-FSK handshake), 1-CW LDPC
control frames with the R1/4 fast path and the control salvage (`robustDecodeSingleCW`), the burst
descriptor and its known-bit decode, the sequential multi-CW LDPC path of `decodeFrame` (multi-CW control
frames, the variable-CW large OFDM block), the carrier-LDPC interleaver (PHY_MASK_V1, also on turbo
frames), DATA_REPAIR, MC-DPSK frames, `SoftCombineBuffer` (the turbo chase) and `ULTRA_HARQ_DEBUG_*`
(`soft_combine.cpp`), the v2 data-frame layout (pad frames, a frame that does not fit the compact one).

**Behaviour.** None under the defaults (every deleted branch was the `ldpc` arm or unreachable from it).
Off the defaults: the sequential multi-CW LDPC path no longer channel-deinterleaves codewords 1.. of a
frame whose header gives a fixed-range count (no encoder ever channel-interleaved such a frame: the only
sequential multi-CW OFDM frames are control frames and the variable-CW block); a frame-layer size for
R1/3 / R7/8 / AUTO is the codec's 324 bits.

**Tests.** The last ctest `ENVIRONMENT` pins are gone (BUG-TEST-GAP-FAST-DEFAULT closed).
ConnectionAdaptive under turbo frames, run with its `CHECK` early return stripped, failed 26 checks, all
LDPC v2 payload geometry; rewritten, sizes from the production helpers (`ofdmSessionPayloadCapacity`,
`ofdmFixedFrameInfoBytes`, `FILE_DATA_OVERHEAD`): the forced R1/3 cw1 8-byte fixtures moved to the
smallest production geometry, QPSK R1/4 cw1 (12 bytes); the stale-geometry oversize chunk is capacity
+ 1; the selector rows are QPSK R3/4 cw8 467 B and 8PSK R2/3 cw12 635 B (were 456 / 624 with the 19-byte
v2 header). No production geometry is below FILE_START's 11 bytes any more, so "reject a file that
cannot carry FILE_START" became a sweep (every implemented rate x 1..16 codewords, OFDM and MC-DPSK
compact, carries FILE_START) and the queued-file terminal failure is triggered by the file vanishing
before the turn opens. 944/944 with the early return stripped. BurstStaleGeometry: its "exactly 4 frame
decodes" contract counts turbo decodes (above). WaveformPolicy: LDPC arms folded, `WaveformPolicyLdpc`
deleted, force-parser R1/3 rejection added. FrameV2: the LDPC HARQ counterfactual case deleted, `frame
info sizing == LDPC codec k for every code rate` added (fails on the base: R1/3 216 vs 324).
IterativeChestRemod: the round trip runs on the turbo frame (the production re-encode; 144 cases, the
channel-interleave axis gone). TurboDataFrame (air size = cw x 81 bytes), TrafficProfile, SoftCombine,
Protocol (tiny geometry QPSK R1/4 cw1), PeakControl updated.

**Verification.** Build clean, no new warnings. `ctest --test-dir build -j3 -E
"TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`: 132/132 passed. Replay corpus
(`tools/replay_corpus.sh`, 15 cases / 30 bundles - the 14 of the corpus plus `wb_good5_s44_misses`,
added meanwhile - fingerprinted with the base e81adb89 and with this change): IDENTICAL, every bundle
decodes to the same frame sequence.

## 2026-12-04 — one LLR reliability model for every constellation (R14): up to ~1 dB at the low-SNR floor, fewer frame losses on fading

The OFDM LLR noise per carrier came from three per-modulation pieces: the channel-estimate-error term
eps_H (`nv = (sigma^2 + err_var*|H|^2)/(|H|^2 + sigma^2)`) for QPSK/8PSK only, a "soft gray zone"
inflation `(gamma + 0.5)/gamma` for 16QAM and up, and a relative-fade inflation (against the frame's
mean |H|^2) for QPSK/8PSK; then the demapper multiplied by `1 + 10 x Var(|eq|)/E|eq|^2` per carrier.
That last term counted the radial thermal noise (already in nv) and every QAM constellation's own
ring spread as "channel instability": at AWGN 1 dB it multiplied nv by ~5.
Now: eps_H for every constellation, both inflations deleted, and the demapper inflates only on the
EXCESS |eq| variance - minus the radial noise nv/2 and the constellation's ring spread (computed from
the grid geometry, `constellationRelativeRingVariance`), with the EMA's 2/(2-alpha) estimator factor.
The per-modulation CE margins stay (removing them was mixed).
Measured with measure_ack_fer (the production StreamingEncoder/Decoder burst path), 5 seeds x 48
burst groups per point, FER head -> now:

| rung | channel | head | now |
|---|---|---|---|
| QPSK R1/2 | AWGN 1 dB | 96.5 % | 59.0 % |
| QPSK R1/2 | AWGN 2 dB | 10.2 % | 6.2 % |
| QPSK R2/3 | AWGN 4 dB | 5.1 % | 2.1 % |
| 8PSK R2/3 | AWGN 8 dB | 1.4 % | 0.5 % |
| QPSK R1/2 | Good 6 dB | 33.4 % | 29.2 % |
| QPSK R2/3 | Good 10 dB | 23.9 % | 20.9 % |
| 8PSK R2/3 | Good 16 dB | 17.0 % | 12.6 % |
| 8PSK R2/3 | Moderate 18 dB | 7.4 % | 6.2 % |
| 16QAM R2/3 | Good 18 / 20 dB | 22.5 / 14.9 % | 20.2 / 12.4 % |
| 32QAM R2/3 | Good 24 dB | 6.3 % | 5.5 % |

No point got worse (arms tested: the head, eps_H alone, without the CE margins, without the
adaptive inflation, and the excess form; full tables in the session record). Deleting the adaptive
inflation outright won AWGN (QPSK R1/2 1 dB 43.7 %) but lost 16QAM on fading (Good 18 25.9 %); the
excess form keeps both. The rate controller's EVM thresholds and latent anchors were measured on
the old LLRs; with lower FER per rung they are now conservative (they may under-climb slightly),
not unsafe.

## 2026-12-04 — R3 leftovers: an unused sync interface, a never-read buffer, a constant parameter

`src/sync/sync_interface.hpp` (`ISyncMethod`, naming classes that never existed) was included nowhere;
`OFDMDemodulator::Impl::demod_data` was only ever cleared; `createOFDMSymbol`'s `include_pilots` was
`true` at both remaining calls. Deleted. Docs: ADDING_NEW_WAVEFORM no longer lists the removed
`ofdm_cox_waveform`; BUILD_SYSTEM no longer lists the retired `cli_simulator` / `test_waveform_simple`;
REMOVAL_BACKLOG R6 marked obsolete (the carrier-LDPC interleaver is live: PHY_MASK_V1 negotiation) and
the second "R3" renamed R3a. No behaviour change.

## 2026-12-04 — R3 finished: the test-only Schmidl-Cox chain deleted

The Schmidl-Cox (S-C) OFDM preamble and its self-synchronizing receive chain had no production
caller: OFDM_CHIRP finds its frames with its own chirp / warm-LTS / frame-structure detectors
(`ofdm_chirp_waveform.cpp`, `src/sync/`) and demodulates them with
`OFDMDemodulator::processPresynced`. Only tests and `tools/test_throughput.cpp` called
`OFDMDemodulator::process()`; `searchForSync` and `Impl::detectSync` had no caller at all. Deleted,
with no production behaviour change:

- **TX** (`modulator.cpp`): `generatePreamble`, `createSchmidlCoxSTS`, and `g_logged_tx_pilots` with
  the one-shot TX-pilot DEBUG dump it gated (only `generatePreamble` re-armed it, so in production it
  printed once per process, at LOG_DEBUG).
- **RX**: `OFDMDemodulator::process()` (the S-C plateau search and its streaming SYNCED loop),
  `searchForSync` (`ofdm_sync_adapter.cpp`, file deleted), `getLastSyncOffset`; in `ofdm_sync.cpp`
  `hasMinimumEnergy`, `toAnalytic`, `measureSchmidlCoxCorrelation`, `measureAnalyticCorrelation`,
  `measureCorrelation`, `detectSync`, `estimateCoarseCFO`, `refineLTSTiming`; the state only they
  used (`idle_call_count`, `last_sync_offset`, `noise_floor_energy`, `sync_threshold`,
  `manual_timing_offset`, the `lts_passband_I/Q` templates built in `generateSequences`), the
  sync-search constants of `demodulator_constants.hpp`, and `ModemConfig::sync_threshold`.
- **Dead accessors** (no caller, bare-name grep over `src/ include/ tests/ tools/ scripts/`):
  `OFDMDemodulator::getChannelQuality` (with the write-only `Impl::updateQuality`, its `quality`
  member and the `ChannelQuality` struct), `OFDMDemodulator::setActiveLDPCBlockSize` (the getter
  stays; the block is the fixed 648), `ModemEngine::getDPSKModulation` / `getDPSKConfig`
  (`dpsk_config_` stays, `modem_mode.cpp` logs it), `StreamingEncoder::getPaprReductionThresholdDb`
  (the threshold member stays, `streaming_encoder.cpp` reads it).
- **KEPT:** `Impl::estimateCFOFromTraining` (now the only function in `ofdm_sync.cpp`):
  `processPresynced` calls it when no CFO was set. Production always sets one
  (`OFDMChirpWaveform::process` calls `setFrequencyOffsetWithPhase` just before `processPresynced`),
  so the branch is idle there but reachable; keeping it is the zero-change choice.

**The "S-C correlation primitive is reused by warm-LTS sync" claim (CLAUDE.md, the R3 KEEP) was
wrong.** The `ofdm_sync.cpp` functions are members of the private `OFDMDemodulator::Impl`
(`src/ofdm/demodulator_impl.hpp`, included only by `src/ofdm/*.cpp`); nothing in `src/waveform/`,
`src/sync/` or `src/gui/modem/` called one. The warm-LTS detector, `OFDMChirpWaveform::detectDataSync`
(`ofdm_chirp_waveform.cpp:966`), computes its own S-C-style metric on its own Hilbert signal
(`data_sync_hilbert_`): `evaluate_offset` (`:1060`) accumulates `P += std::conj(s1) * s2` of one
symbol against the next, next to an LTS matched filter. It is untouched. CLAUDE.md corrected (mode
notes, OFDM_COX paragraph, waveform-table note, Known Limitations, the `src/sync/` line).

**Tests** (a case that tested the S-C chain itself was deleted; one that tested production code
through the S-C framing was ported to `generateTrainingSymbols` + `processPresynced`):
- `SyncDetection` - **deleted**. All five cases measured S-C timing accuracy (`getLastSyncOffset`).
  No production coverage lost: acquisition timing is covered by WaveformLoopback, BurstStaleGeometry,
  StreamingSignalPolicy and the structure-acquisition tests.
- `WavLoopback` - **deleted**: S-C sync + demod + LDPC through a test-local 16-bit WAV writer/reader.
  Its `--generate/--decode` lab modes need a self-synchronizing receiver; `ultra ptx`/`ultra prx`
  (ModemEngine, CTest CliLoopback) do that job now. Lost: the round trip of the test's own WAV code
  (not production code).
- `Throughput` (`tools/test_throughput.cpp`) - **deleted**: a print-only report with no assertion, on
  the 512/30 geometry with OFDM DQPSK, the legacy `Interleaver`, an S-C preamble and an old
  CLAUDE.md threshold table. Nothing lost. `scripts/coverage_report.sh` and `docs/BUILD_SYSTEM.md`
  no longer name it.
- `ComprehensiveModem` - **ported**. LDPC and LLR sections unchanged. Full chain: [LTS x2][data] +
  `processPresynced` at 20/10/5/3 dB full-band AWGN, QPSK R1/4, two codewords; a failed decode at
  >= 5 dB now counts as a failure (the old code returned without counting it). The S-C CFO
  *estimation* section became CFO *correction* with the acquisition's CFO supplied: TX offset
  (`tx_cfo_hz`) 0, ±5, 7.3, ±10, 15, -23.5 Hz must decode and end on the offset. Negative control:
  withholding the CFO fails 7.3 Hz and up (±5 Hz the LTS residual correction recovers by itself).
  Lost: the accuracy check of the S-C coarse CFO estimator (deleted code).
- `Layers` - **ported**: Layer 5.2 used the S-C preamble only to reset the modulator NCO; it now calls
  `generateTrainingSymbols(2)` and checks the two symbols' length. Nothing lost.
- `OFDM` - **ported**: the S-C preamble-length check is gone, and the call that fed preamble-less noise
  to `process()` ("does not crash") became a presynced round trip on the wideband geometry (1024 FFT,
  59 carriers, pilots every 10): LTS x2 + 162 bytes, 25 dB full-band AWGN, QPSK / 8PSK / 16QAM, 0
  hard-decision errors in 1296 bits each. Coverage gained.

**Docs:** `MODEM_INFRASTRUCTURE_MAP.md` (S-C receive row, `generatePreamble` / `createSchmidlCoxSTS`
rows and the OFDM_COX registry row marked deleted, §7 items 1-2 done, §8 OFDM_COX note; drifted
anchors corrected while there: `createOFDMSymbol`, `generateTrainingSymbols`, `detectDataSync`, the two
demap rows, the `processPresynced` CFO invariant, `presets::balanced`), `REMOVAL_BACKLOG.md` (R3 done),
`CLAUDE.md`, `COVERAGE_MAP.md`, `BUILD_SYSTEM.md`.

**Verification:** Release build, no new warnings (the parent commit's single third-party
`stb_image_write.h` warning only). `ctest -E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`:
130/130 passed (133 before, minus the three deleted). No deleted symbol is referenced in `src/ include/ tests/ tools/ scripts/` or CMake.

## 2026-12-04 — a replay corpus and a compare script for behaviour-neutral refactors; `ultra_replay` runs the station's ModemEngine

**Why.** A gate run is real time and not reproducible on fading channels (the same binary and seed
gave 940 and 1000 bps), so it cannot show that a refactor (the planned RX acquisition
simplification) left the receiver unchanged. A replay of recorded audio through one thread in fixed
blocks can.

**What was broken.** (1) `ultra_replay` decoded nothing of a current session (BUG-REPLAY-BARE-DECODER):
its runner drove a hand-configured `StreamingDecoder` - no bare-chirp PING reception, the decoder's
own MC-DPSK default (512 samples/symbol, the engine runs 1024, so the fixed CONNECT was sized 46080
samples instead of 92160), no carrier-LDPC interleaver (PHY_MASK_V1 is negotiated by the protocol: every
OFDM codeword failed), no burst-group callback. An AWGN 20 dB gate session replayed to zero frames.
(2) A gate session's diagnostics hold no audio (in `-sim` `App::pollOtaRx` never reaches
`DiagnosticsRecorder::recordRx`), `ultra_report --create` bundles a fresh session of its own, journal
lines have 1-second timestamps, and both gate stations wrote their journals into one folder
(BUG-DIAG-BUNDLE-NO-SESSION-AUDIO, open). (3) The replay parser did not know the GUI's journal labels
("OFDM 500 Hz" replayed as MC-DPSK, "MC-DPSK 8 carriers", "16FSK-F").

**What changed.**
- `src/replay/replay_runner.cpp`: the runner drives a `ModemEngine` in synchronous mode (both
  dual-listen decoders, the engine's MC-DPSK profile and geometry, the callsign filter, a chase buffer)
  and applies the station's protocol actions to it as `StationCore` / `wireModemToProtocol` do:
  connection state (control-only receive, connected, bare-chirp PING reception, session addresses),
  negotiated waveform, data mode, PONG, PHY_MASK_V1, handshake confirmed, connect waveform, crossings,
  tone-ACK monitor arms. Actions apply 100 ms after their live time (`ReplayOptions::action_delay_ms`):
  most react to the frame just decoded, and the station's own transmission then blanks its receiver for
  longer. It reports every delivered frame, every burst group and member, every PING and every tone ACK.
  `ultra_replay_lib` links `ultra_modem_engine_tools` instead of compiling the decoder sources.
- `src/replay/event_timeline.*`: `StationAction`s parsed from the journal and the bundler's `replay`
  events; the GUI's waveform and 16-FSK labels parse. `divergence_report.*`: the JSON lists every
  replay frame in decode order (`replay_frames`, with an FNV-1a 64 `payload_hash` and burst
  group/member). `bundle_loader.*`: manifest `local_call` / `peer_call`. `ultra_replay --version`.
- `tools/gui_qso_scenario.sh`: each station keeps its journal in `OUT/diagnostics/<station>`
  (`ULTRA_DIAGNOSTICS_DIR`).
- `tools/make_replay_bundle.sh OUT`: a `--record` gate run -> one bundle per station (RX audio as the
  modem was fed, float32; the journal on the GUI log's ms clock - app.start, MODE_CHANGE /
  WAVEFORM_CHANGE, state changes and the PONG paired with their log lines; `replay` events from the log
  for what the journal lacks; the station's debug log; the gate verdict).
- `tools/replay_corpus.sh`: `--record` (14 cases), fingerprinting (`OUT/<case>/<station>.fp`: the
  decoded frame sequence - mode, type, sequence, CRC, burst group/member, codeword counts, sizes, payload
  hash; no times or floats) and `--compare A B` (exit 1 on any difference). docs/REPLAY_CORPUS.md.

**Corpus** (`~/Projects/ultra-replay-corpus`, outside git, 267 MB, recorded at 9fe49249 + this change's
gate script; seed 42, hardware TX model, every gate PASS; mode = what the data frames decoded at):

| Case | Mode | Goodput | Case | Mode | Goodput |
|---|---|---|---|---|---|
| wb_awgn20_cfo7 | QPSK R1/2 | 960 | mc_awgn-5 (1 KB) | MC-DPSK, 16FSK-F frames | 40 |
| wb_awgn3 | QPSK R1/4 | 240 | mc_good-3_cfo7 (1 KB) | MC-DPSK, 16FSK-F frames | 40 |
| wb_good20_cfo7 (4 KB) | QPSK R2/3 | 1190 | nb_awgn20_cfo7 | 500 Hz 8PSK R2/3 | 400 |
| wb_good10_cfo7 | QPSK R1/2 | 550 | nb_awgn0 | 500 Hz QPSK R1/2 | 150 |
| wb_good5 | QPSK R1/2 | 320 | nb_good10 | 500 Hz QPSK R1/2 | 230 |
| wb_moderate15 | QPSK R1/2 | 910 | nb_moderate20 | 500 Hz 8PSK R2/3 | 390 |
| wb_poor15 | QPSK R1/2 | 820 | wb_dip0 (4 KB, 30 s at 0 dB) | 8PSK R2/3 | 470 |

**Verification.** Replay vs the live station (counts from each bundle's GUI log): burst members decoded
/ failed, frames delivered, PINGs and tone ACKs are equal on 27 of 28 bundles (e.g. wb_good5 BRAVO 19/11
members, wb_awgn3 BRAVO 30/4 and 4 frames, mc_awgn-5 BRAVO 24 frames, every sender's tone ACKs). The
28th, nb_awgn20_cfo7 BRAVO, has one frame more: the closing DISCONNECT, which arrived 0.3 s before the
gate stopped the station and which the replay decodes in its 3 s tail. Determinism: the same build
replayed the corpus twice (`-j 2`, then `-j 1`): all 28 fingerprints identical
(`tools/replay_corpus.sh --compare`). The decoder's wall-clock gates are a residual risk
(BUG-DECODER-WALL-CLOCK-GATES). A full corpus replay takes ~150 s of CPU (~17x real time). CTest
`Replay` (now with a ModemEngine-sent CONNECT fixture, the frame sequence in the JSON, the GUI labels),
`Diagnostics`, `CliLoopback` pass; full build clean.

## 2026-12-04 — a structure lock past the declared group no longer waits a data frame (BUG-STRUCTURE-LOCK-STALE-GROUP-WAIT)

An unmarked structure lock while a descriptor-declared group is known is taken for a member found
after a missed head, and its readiness waits for that member's whole frame. `have_burst_descriptor_`
(the transfer's geometry latch) stays set for the whole transfer, so after a lost group the NEXT
group's descriptor - also an unmarked structure lock - waited a full data frame before it was decoded
(500 Hz QPSK R1/2: 6.1 s). At each decoded descriptor the decoder now records its group's span (start
= descriptor end + the full anchor; frame count), and the member wait applies only to a lock before
start + (N+1) member strides (`streaming_decode_policy::structureLockInDeclaredGroup`, CTest
StreamingDecodePolicy; one stride of margin for clock drift and the turn's lead-in). The decoder logs
"Structure lock past the declared group" when it skips the wait. GUI A/B (4 KB, 500 Hz AWGN 0 seeds
42/43, Good 10 seed 43, plus wideband Good 5 / Moderate 15): the condition did not arise in those runs
(no skip logged), so their differences are run-to-run spread on identical behaviour; the fix is
carried by its mechanism (the 6.1 s log) and the policy test.
Also logged: BUG-WARM-HANDOFF-LIGHT-SEARCH-GRINDS and BUG-LIGHT-SYNC-THRESHOLD-BY-MODULATION.

## 2026-12-04 — ModemEngine's receive queue no longer grows for a whole session

`ModemEngine::deliverFrame` pushed every decoded frame into `rx_data_queue_` under `rx_mutex_`, and
nothing ever read the queue (the frames reach the protocol through the raw-data callback); only
`reset()` emptied it. A station that stays up for hours kept every received frame in memory. The
queue and its mutex (no other user) are deleted. No behaviour change. Found by the dead-function
audit.

## 2026-12-04 — dead functions deleted (name-count audit)

A name-count scan over `src/ include/ tools/ tests/` listed functions mentioned only by their own
declaration and definition. Each was re-checked by hand (bare-name grep over the whole tree incl.
python/shell tools, CMake and docs; no virtual override, no function pointer / `std::function` /
gRPC / TNC / ImGui binding) and deleted with the state and helpers only it used. No behaviour change:
nothing called any of it.

- **Audio / DSP / FEC:** `ChannelBusyDetector::setNoiseFloorEstimateRmsCeiling` (the config field
  stays); `FFT::inverseReal`; `FrameInterleaver::totalFrameBytes`; `LDPCEncoder::getCodedSize`.
- **GUI:** `App::ensurePttReady` (`ensurePttReadyLocked` stays); `WaterfallPalette::createGrayscale` /
  `createHeat`, `WaterfallWidget::setPalette`.
- **ModemEngine:** `setFilterEnabled`, `isPaprReductionEnabled` (and the encoder getter
  `getPaprReductionEnabled` it alone read), `transmitRawOFDM`, `hasReceivedData`, `getReceivedText`
  (and `getReceivedData`, read only by it), `getCurrentSNR`, `getChannelQuality` (returned a default),
  `recommendWaveformMode`, `setDPSKMode`.
- **StreamingDecoder / StreamingEncoder / SyncController:** `getBufferFillPercent`,
  `getFrameArrivalSnapshot` + `FrameArrivalSnapshot` and the five `SyncController` accessors only it
  read (`warmSyncActive`, `lastFrameArrivalValid`, `lastFrameStartSample`,
  `lastFrameArrivalErrorValid`, `lastFrameArrivalErrorSamples`); `setPaprReductionThresholdDb` (the
  threshold member keeps its default), `encodeDataOnly`, `verifyConfigMatch`.
- **OFDM:** `OFDMModulator::generateProbe` + its scratch buffer; `OFDMDemodulator::getData`,
  `setTimingOffset`, `dataAidedRetainedSymbolCount` / `dataAidedRetainedCarrierCount` (the data-aided
  estimator itself is untouched); `Impl::measureRealCorrelation` (+ `MIN_ENERGY_THRESHOLD`, its only
  user) and `Impl::trialDemodulate` (+ the unused `HUNT_NEED_MORE_SAMPLES` and the hunting-mode
  `ultra/fec.hpp` include, R20 leftovers); the `ChannelEstimator` class (`ultra/ofdm.hpp`, never
  constructed).
- **Simulator / OTASim client:** `SimulatedChannel` signal capture (`setSignalCaptureEnabled`,
  `setSignalCaptureMaxSamples`, `clearCapturedSignals`, `getCapturedSignals`, `CapturedSignals`, the
  capture members and helpers - capture was never enabled), `setNoiseOverlay` (+ the overlay state and
  `applyOverlay`, never armed), and the unused B->A direction (`transmitFromB`, `receiveForA`, the
  B->A model, queue, mutex and CFO phase; every user drives A->B); `WattersonChannel::fadingMagnitude`;
  `OtaAudioBackend::waitForRxSamples` and its condition variable (the two `notify_all` had no waiter).
- **Protocol / waveform:** `Compression::maxCompressedSize`; `FileTransferController::calculateCRC32File`
  (+ `calculateCRC32(std::istream&)`, read only by it); `ControlFrame::makeProbeAck`, `makeGroupNack`,
  `makeBeacon`, `makeModeChangeByHash`, `makeProbeAckByHash`, `makeAckByHash`, `makeNackByHash` (the
  `FrameType` wire values stay); `MCDPSKWaveform::setCarrierCount`; `WaveformFactory::recommendMode`.
- **R4 (REMOVAL_BACKLOG):** the never-implemented `fec::CodecType` entries `LDPC_5G`, `CONVOLUTIONAL`,
  `TURBO`, `POLAR`, `REED_SOLOMON` and their factory registry rows; `CodecType::LDPC` and the factory
  API stay; CTest CodecFactory now expects a one-row registry ("polar" throws as an unknown name).
- **R3 (REMOVAL_BACKLOG), partial:** `generateProbe` went (above). The Schmidl-Cox preamble generator
  (`generatePreamble`, `createSchmidlCoxSTS`, `g_logged_tx_pilots`) stays: it has no production caller,
  but it feeds the S-C receive chain (`OFDMDemodulator::process()`) in six CTests (SyncDetection,
  WavLoopback, Throughput, ComprehensiveModem, Layers, OFDM), the only tests of the S-C primitives the
  backlog keeps. That chain itself has no production caller either (production uses
  `processPresynced`; `OFDMDemodulator::searchForSync` and `Impl::detectSync` have no caller), so R3
  is to be finished together with it (map §7 item 2).

Kept although the scan listed it: `OFDMDemodulator::setActiveLDPCBlockSize` (the LDPC block-size /
Z=81 lifecycle belongs to another change).

**Docs:** `MODEM_INFRASTRUCTURE_MAP.md` (Schmidl-Cox TX rows, `CodecType` row, factory heuristics, §7
items 1-3), `REMOVAL_BACKLOG.md` (R3 partial, R4 done).

**Verification:** Release build, no new warnings (same set as the parent commit). `ultra/dsp.hpp`,
`ultra/fec.hpp` and `ultra/ofdm.hpp` reach nearly every target, so every CTest ran except the six
real-time `TncScenario*` and the three that launch `ota_simulator` (`OtasimServeSmoke`,
`UltraGuiOtaClient`, `UltraTncSimAudio`; they build): 133/133 passed.

## 2026-12-04 — dead debug dumps and the per-search warm-window trace deleted

`g_debug_dumps_enabled` (streaming_decoder_debug.hpp) was never set true anywhere, so the decoder's
buffer snapshots at 24k/48k/72k/96k samples and the search-buffer dump were unreachable; the header
and both dumps are gone. `ULTRA_S16_TRACE_WARM_WINDOW` (two logs in `SyncController`, from the June
warm-sync investigation) called `getenv` uncached on every search pass; deleted. No behaviour change.

## 2026-12-04 — the engine's codec scaffold and the disabled member re-slice deleted

`ModemEngine` kept an LDPC `ICodec` (`decoder_`) that it created and re-rated on every mode change
and never decoded with (each StreamingDecoder owns its codec), plus `setCodecType` /
`getCodecType` (no caller), `recommendCodecType` and `getCodecForWaveform` (no caller; every branch
returned LDPC "until convolutional is implemented") and `recommendMCDPSKCarriers` (no caller; always
8 - the tests use `WaveformFactory`'s). `StreamingDecoder::setCodecType` was only ever called with
the LDPC type it already held (a no-op). All deleted; `fec::CodecFactory` and its CTest stay.
The burst member path also carried a `constexpr bool kBurstPerFrameTimingRetry = false` block - ~50
lines re-slicing a member on its own LTS timing estimate, the behaviour INV-SCO-001 forbids (§14.25)
- deleted, the rule kept as the comment. No behaviour change.

## 2026-12-04 — the dead Z=81 lifting plumbing deleted

The `ULTRA_LDPC_Z` knob went 2026-08-02 and the unreachable Z=81 receive paths 2026-11-29, but ~280
places still carried a lifting size: `lifting_z` parameters through frame sizing, the frame
encode/decode helpers, the compact OFDM frame, the ARQ's fixed-frame geometry, the airtime and
timeout formulas and the HARQ key, each with a `lifting_z == 81 ? ... : ...` branch. Every source of
the value was the constant 27: `physical_data_z` in `configureArqForCurrentDataMode`, the
`lifting_z`/`z`/`pad_z`/`data_z` constants in connection_arq.cpp and connection_rate.cpp, the four
`setFixedFrameGeometry(cw, 27)` calls (the ARQ normalised anything else to 27 or 81 and only tests
passed 81), `kLiftingZ`/`ldpc_z` in StreamingEncoder, `active_lifting_z`/`peek_lifting_z`/`ldpc_z_da`
in the OFDM decode, the literal 27 in OFDMChirpWaveform's frame sizing. The only 81 outside tests was
`TrafficProfile`'s file class, a header no production file includes. So Z=27 is now simply the code:

- **Deleted:** every `lifting_z`/`data_lifting_z` parameter and Z=81 branch in frame_v2
  (`encodeFixedFrame`, `decodeFixedFrame`, the turbo frame helpers, `ofdmFixedFrameInfoBytes`,
  `ofdmSessionPayloadCapacity`, `makeFixedDataFrame`, the encoder/decoder caches now keyed by rate
  only), `ofdm_frame::*`, `connection_policy` (`ldpcCodewordBits`, the wide-OFDM symbol/sample/
  timing/airtime/budget functions, `unifiedBurstAckTimeoutMs`), `minSamplesForCWCount*`,
  `robustDecodeSingleCW`, `makeOFDMBurstPadPayload`; `getFixedFramePayloadCapacityZ` (callers use
  `getFixedFramePayloadCapacity`, equal for every 802.11n rate); `SelectiveRepeatARQ::
  setFixedFrameGeometry`/`setFixedFrameLiftingZ`/`getFixedFrameLiftingZ` (`setFixedFrameCodewords`
  holds the abort-on-change logic); the HARQ key's `lifting_z` (constant in every key, so key
  equality is unchanged) and `TrafficProfile::ldpc_lifting_z`; the constant `z=` field of the log
  lines that printed it (SR-ARQ, the Connection ARQ setup line, OFDM encode / turbo decode,
  HARQ_DEBUG, the `arq_data_tx` diag line; no script parses it). The Z=81 arm of the OFDM ACK
  timeout (`physical_data_z == 81 ? unifiedBurstAckTimeoutMs : computeWideOFDMAckTimeoutMs`) folded
  to the Z=27 arm.
- **Renamed:** `getBytesPerCodewordZ(rate, 27)` -> `ldpcInfoBytesPerCodeword(rate)`, same value
  (the codec's k / 8); it differs from `getBytesPerCodeword` only for R1/3 and R7/8, whose
  `getInfoBitsForRate` entries disagree with the codec (it runs R1/2's matrix) - kept as found.
- **Parameters dropped mid-signature** (`makeFixedDataFrame`, `decodeTurboFixedFrame`,
  `ofdm_frame::encode/parseHeader/decode/decodeStatus`, `wideOFDMWireBurstSamples`,
  `wideOFDMBurstFrameBudget`, `unifiedBurstAckTimeoutMs`, `minSamplesForCWCountExplicit`): every call
  was rewritten by argument position with a script that asserted the dropped argument was a lifting
  value (27 or a known lifting constant) and stopped on anything else; a re-scan after the build
  shows every call's argument at the old lifting position is now the following parameter
  (capacity, `&hard`, the anchor extra, the control modulation, ...).
- **Kept:** the LDPC codec's lift (`LDPCEncoder/LDPCDecoder(rate, lifting_size = 27)`,
  `ldpc_802_11n::expand(rate, Zp)`, `hasFourCycle`, ~20 lines of parameterisation, no Z=81 table):
  no production path constructs Z=81 any more, but CTest `LongLiftLDPC` is also the Z=27 girth and
  encoder/decoder round-trip regression and `MultiblockLDPC` never used Z=81, so neither test exists
  only for it. BURST_HEADER byte 5 is still written as 27 (air bytes unchanged). The generic
  `FrameInterleaver`/`hasSubFixedFrameSoftBits` codeword-length parameters stay.
- **Tests:** deleted the Z=81-only cases (FrameV2 cw4/Z81 and R3/4 cw3/Z81 round trips,
  SelectiveRepeat cw4/Z81 serializer and lifting-only regrid, SoftCombine lifting partition,
  StreamingDecodePolicy cw3/Z81 peek, TrafficProfile n=1944 frame round trips, ConnectionAdaptive's
  "wrong long timing" check, the Z=81 cells of ConnectionPolicy's ACK-timeout matrix and of FrameV2's
  encoder-cache case). LatentRateController's MPG@20 table priced its 8PSK R2/3 rung as cw4/Z81; a
  cw12/Z27 frame has the same coded (7776) and information (648 B) bits, so the table is unchanged.
- **No behaviour change:** no air byte, timing, capacity or decode changed (every removed branch was
  the 81 arm of a value that was always 27). Build: no new warnings. CTest subset
  `Frame|Ldpc|LDPC|Selective|Soft|Traffic|Iterative|Latent|Decode|Connection|Streaming|Burst|Waveform|Turbo|Evm|Policy|Protocol|Arq|ARQ`:
  46/46 passed (the same 46 tests as at the base, all passing there too). GUI gate not run: nothing on
  the air or in any timing changed.

## 2026-12-04 — the dead carrier-gamma pipeline deleted (and the unused LTS-noise getter)

Every OFDM data frame of a burst group had its per-carrier |H_k|^2/sigma^2 snapshot copied out of the
demodulator (`getCarrierGammaSnapshot`), summed per group in the decoder, renormalized to the in-band
SNR at the group's end, handed through the binding and `ProtocolEngine` to
`Connection::setBurstCarrierGammas`, and stored in a four-deep ring - which nothing read. Its consumer
(the "RX-authority predictive" EESM up-jump gate, docs/RX_AUTHORITY_PREDICTIVE_2026_07_07.md) went
with the legacy SNR-anchor ladder (R14, 2026-11-25); the code's own comment said only the
`ULTRA_GAMMA_DOMAIN_LOG` diagnostic fed on it, deleted today. Deleted: the accumulator, the finalize
step, the getters on the decoder, engine, waveform and demodulator, the binding call, the
`ProtocolEngine`/`Connection` setters and the ring. `getLastLTSNoiseVariance` lost its last caller
with `ULTRA_COH_DIAG` and went too. `protocol/link_abstraction.hpp` (EESM model, used by
`measure_ack_fer` and its test) stays. No behaviour change: nothing read the values.

## 2026-12-04 — obsolete diagnostic and genie knobs deleted

Operator-requested dead-code cleanup of the real-time receive paths. Every knob below was default-off,
and no CTest, script, CI job or tool set it; each knob's getenv, helpers, gated branches, state and log
lines are gone. No behaviour change with the knobs unset: every line that ran without them is kept.

- `ULTRA_QAM16_GENIE_TIMING_CFO`, `ULTRA_QAM16_GENIE_CHANNEL_TWOPATH_LS`,
  `ULTRA_QAM16_GENIE_CHANNEL_DELAY_SAMPLES`, `ULTRA_QAM16_GENIE_SIGMA_EMPIRICAL`: driven only by the
  retired cli_simulator, and named for one modulation (timing/CFO override in sync acquisition and
  decode, a two-path LS channel oracle in the pilot tracker, a measured-sigma override in the demapper).
- `ULTRA_GENIE_LTS_FREEZE`: documented as an invalid oracle (one noisy LTS snapshot held over the frame,
  not perfect CSI; `genie_true_h.hpp`, `iterative_chest.hpp`). Its frozen LTS copy went with it.
- `ULTRA_FAILURE_ATTRIBUTION`: the FAIL_ATTR frame log and the per-symbol/per-carrier equalizer
  attribution behind it (`recordFailureAttributionSymbol`, `getFailureAttributionDiagnosticsText` on
  `OFDMDemodulator` and `IWaveform`). The recorder ran on every QAM symbol even with the knob unset (its
  results were read only by the log), and the demapper called `getenv` uncached per carrier per symbol.
  `current_data_symbol_index_` (the scattered-pilot pattern index) was reset in the attribution reset;
  the four call sites now reset it directly.
- `ULTRA_RX_LAG_DIAG`: marked TEMPORARY (streaming decoder and burst drain).
- `ULTRA_PSYM_DIAG`, `ULTRA_COH_DIAG`, `ULTRA_NULL_DIAG`, `ULTRA_GAMMA_DOMAIN_LOG`,
  `ULTRA_CONSTELLATION_DIAG`: per-symbol / per-carrier / per-frame logs from closed June investigations.
  The group's renormalized carrier gammas are still computed and forwarded; only the log went.
- `ULTRA_DUMP_CFO_PREFIX` / `ULTRA_DUMP_CFO_CALLS`: the `toBaseband` pre/post-CFO sample dump; its lazy
  init was not thread-safe.
- `ULTRA_DROP_RX_SEQ` (a one-shot ARQ receive drop) and `ULTRA_GUI_OPERATOR_LOG_SLOW_MS` (a sleep in the
  GUI operator-event drain): driven by nothing. The OPERATOR_EVENT log lines lose their `slow_ms` field;
  the other three `ULTRA_GUI_OPERATOR_*` knobs stay.

Also: the stale "CFO pre-correction" comment in `streaming_ofdm_decode.cpp` now describes the code (each
demodulator is handed the frame's total CFO; no pre-correction), `channel_busy_detector.cpp` no longer
cites the removed `ULTRA_CFO_DEBUG_LOG`, and `docs/CFO_CORRECTION_FLOW.md` marks its dump section
removed (the dump's verification harness had already gone with cli_simulator). Kept:
`ULTRA_GENIE_DATA_AIDED` and its TX capture (used by `measure_ack_fer` and `peak_control_measure`),
`genie_true_h`, `ULTRA_PHY_DIAG_LOG`, `ULTRA_HARQ_*`, `ULTRA_E2E_DEBUG_LOG`, `ULTRA_ITERATIVE_CHEST`,
`ULTRA_CHEST_NOISE_SCALE`.

Tests: build clean (no new warnings); `ctest -R "OFDM|Ofdm|Equaliz|Pilot|Chest|Demap|Burst|Streaming|Sync|Connection|Frame|Waveform|Turbo|Cfo|CFO|Snr|SNR|Dual|Evm|Latent"`
-> 100% of 52 passed. No GUI gate: the deleted code ran only with a knob set (the attribution recorder
ran unconditionally but fed nothing but the log).

## 2026-12-04 — a repair group fills the key-down (BUG-REPAIR-TURN-PHANTOM-ANCHOR)

`Connection::prepareUnifiedBurstWindow(repair_turn)` sized every wideband turn that repaired holes (and
every turn after a rung switch) with a second 1.2 s group-start chirp reserved - the chirp-per-group
rule. Under structure acquisition those turns go warm (only the RTO path anchors, and it sizes its own
group), so the repair group went out 1-2 frames short: QPSK R2/3 9 of 11 frames (new CTest case
`test_ack_revealed_repair_turn_fills_the_normal_budget`, which fails without the fix). The unified
window is now sized for a warm group; the argument is gone.
GUI A/B (8 KB, transfer seconds, head -> fix): AWGN 20 46 -> 46; Good 10 seeds 42/43/44 84/86/106 ->
86/86/104; Moderate 15 seeds 42/43 84/59 -> 73/77; Good 5 seed 42 248 (8 timeouts) -> 109 (0). The
logs show the mechanism (Good 10 seed 42 repair groups 4,4,4,3 -> 5,5,5,5); the per-case times are a
wash within run-to-run spread except the Good 5 run, one seed, where the head collapsed. Landed as a
correctness fix: the budget now matches what is sent. The larger version of the same error - every
warm group still sized for the descriptor chirp it no longer carries - is open
(BUG-BURST-BUDGET-COUNTS-ABSENT-CHIRP) and needs its own A/B.

## 2026-12-04 — R11: the phantom short re-anchor term deleted from every airtime formula

`shouldUseWideOFDMShortReanchor` has returned false since 2026-07-07 (the encoder's 100 ms
continuation re-anchor was deleted in May, R4), yet its `continuation_reanchor_ms` / `reanchor_ms`
parameter still ran through `wideOFDMWireBurstSamples`, `wideOFDMBurstAirtimeMs`,
`wideOFDMBurstFrameBudget`, `wideOFDMSackDelayMs`, `computeWideOFDMAckTimeoutMs` and both
unified-ACK-timeout functions, with the never-taken `adaptive_short_reanchor` branches of the ARQ
setup and `ULTRA_SHORT_REANCHOR_CHIRP_MS`. All deleted. The parameter sat mid-signature in two of
them, so each of the 25 calls was rewritten by argument position with a check that the dropped
argument was the reanchor value. No behaviour change (the term was always 0). Two
test_connection_policy cases that priced a 100 ms re-anchor (a configuration production never ran)
now pin the zero-re-anchor formulas.

## 2026-12-04 — infrastructure map reconciled with the code (knob inventory)

An audit of every `ULTRA_*` read in src/ and include/ against `docs/MODEM_INFRASTRUCTURE_MAP.md`
found the map wrong in three ways. (1) Sixteen knobs that the 2026-11-28/29 cleanup froze at their
defaults still had 🟢 ACTIVE / 🟡 EXPERIMENTAL rows (`ASYNC_ACK_NOVELTY`, `BURST_ESC_STREAK`,
`CHEAP_REANCHOR`, `COMMANDED_GEOMETRY`, `CONTROL_WHITEN`, `CRATER_REANCHOR_HOLD`,
`DESCRIPTOR_KNOWN_BITS`, `DESCRIPTOR_WINDOW_ANCHOR`, `ENTRY_PROBE`, `INFLIGHT_RTO`,
`LATENT_RELAX_DB`, `NOTCH_NV`, `OFDM_COMPACT_FRAME`, `SACK_SALVAGE`, `SCO_TRACK`,
`ZF_LLR_UNBIAS`), plus `LDPC_Z`, `LEGACY_OFDM_GROUP_ACK` and `TNC_BULK_ACCUM`, removed long ago:
all now say REMOVED with the commit. (2) Duplicate rows folded (`ADAPTIVE_RTO`, `AUDIO_BUFFER` x3,
`MAX_BURST_AIRTIME_MS`, `TXLAT_DIAG` - one of which claimed the knob was not in the tree). (3) Live
knobs with no row got one (`ALC_MAX_DRIVE`, `CHANNEL_DELAY_MS`, the GUI operator-event knobs,
`HARQ_DEBUG_SEQ/_CW`, `HARQ_SHADOW_FRESH`, `PHY_DIAG_LOG`, `R12/R23/R34_PILOT_SPACING`,
`NARROW_RUNG_CAP`, `TNC_ACCUM_PROBE`, `TNC_FLUSH_LOG`); stale file:line fixed
(`FORCE_DATA_MOD/_RATE`, `CHANNEL_DOPPLER_HZ`, `GENIE_DATA_AIDED`, which only tools read). The §6
"kept on purpose" list no longer names deleted knobs. Docs only.

## 2026-12-04 — waveform follow by agreement (`ULTRA_WAVEFORM_FOLLOW=1`) deleted

Operator decision (remove the rig-A/B baselines). Dual-listen, the default since 2026-11-11, is the
only follow mode: the receiver commands a crossing in its tone ACK and follows when the peer's frames
arrive on the other waveform; only the sender switches on the command. `ULTRA_WAVEFORM_FOLLOW` is now
on/off (`0` off). Deleted with the agreement mode: the receiver applying its own command on the next
tick, its probation and revert window (`upCrossingRevertMs`, `noteRxOfdmBurstAfterCrossing`,
`CrossingProbation`'s receiver side), the receiver's silence crossing (`followReceiverSilenceMs`,
`rx_follow_silence_ms_`), `dualListenActive()` (now `waveformFollowActive()`). The tick's agreement
tail also ran whenever follow was INACTIVE with a down command still stamped (e.g. during a disconnect
teardown), where it would have applied a crossing; that path is gone. No behaviour change under the
defaults otherwise. Tests: four agreement-only WaveformFollow cases and the revert-window policy check
deleted; the remaining agreement-era cases run under dual-listen.

## 2026-12-04 — R15: the chirp-per-group acquisition mode deleted

Operator decision (remove the rig-A/B baselines). Structure acquisition is the only connected
group-start search. Deleted: `ULTRA_BURST_ACQ`; the sender's anchor-skip schedule
(`ULTRA_ANCHOR_SKIP_K`, `ULTRA_ANCHOR_SKIP_CLEAN_STREAK`, `ULTRA_ANCHOR_SKIP_KEEP_STREAK_ON_SWITCH`,
the group ordinal and clean streak - replaced by the one rule they reduced to under structure: a warm
descriptor goes chirp-less after one warm descriptor, `previous_descriptor_warm_`); the descriptor's
`BURST_FLAG_NEXT_LIGHT_ANCHOR` (it was SET on the wire under the defaults, but no receiver read it:
bit 0x04 is now reserved 0 - a payload geometry byte, not one of the descriptor's pinned known bits);
the receiver's announcement stash and its K-gated fast re-anchor escalation; the chirp-mode anchor
forcing of ACK-revealed refills and every DESC-SWITCH (`flushBurstBuffer` lost its
`retransmission_required` argument); `BurstAnchorOptions::keep_skip_streak`. No behaviour change
under the defaults (each deleted branch was the non-default arm).

Kept: a receiver that joins without a handshake (`ultra prx`, the GUI OFDM monitor) still acquires
group starts on their chirps - it has no session CFO and the structure detector's own CFO aliases
beyond +-21.4 Hz - now a process flag (`sync::preferChirpAcquisitionWithoutHandshake()` /
`chirpGroupAcquisition()`) instead of an env value. INV-FAST-001 retired.

Tests: ConnectionAdaptive and BurstStaleGeometry no longer pin `ULTRA_BURST_ACQ=chirp`.
ConnectionAdaptive's three chirp-mode anchor contracts were rewritten for structure (a wideband
DESC-SWITCH and an ACK-revealed refill go warm), and its startup-probe fixture seeds a pessimistic
R1/4 prior: under structure pricing an R1/2-seeded prior climbs by itself and the probe never
launched, which the suite's return-on-first-failure `CHECK` had hidden (16 checks failed, 1 showed).
BurstStaleGeometry runs its trials on the handshake-less chirp search. The anchor-skip unit tests
were deleted or rewritten (SyncControllerPhase, StreamingFramePolicy).

## 2026-12-04 — R19 + R18: the ULTRA_FAST umbrella and the July latent anchors deleted

Operator decision (2026-12-04): remove the rig-A/B baselines. `include/ultra/fast_profile.hpp` is gone;
its members' defaults are unconditional (structure acquisition, turbo data frames, the EVM climb, the
measured entry floors 0.5 / 2.0 dB); each member knob still overrides. The July 2026 latent set is gone
with `ULTRA_LATENT_ANCHORS`: the measured table, slope 0.41 and the anchor-consistent seed are the only
calibration. Tests: the July ranking test deleted (and the July set no longer leaks into the rest of
LatentRateController - its tests reset it to July on exit); ConnectionAdaptive's bootstrap reference
seeds like production; ConnectionAdaptive and BurstStaleGeometry pin `ULTRA_BURST_ACQ=chirp;
ULTRA_DATA_FEC=ldpc` (BUG-TEST-GAP-FAST-DEFAULT, until R15 and the LDPC data-frame baseline go).
No behaviour change under the defaults.

## 2026-12-04 — one exit path for a burst group (fixes a late-join flag leaking into the next group)

A burst group ends five ways (delivered on member silence, delivered on its tail, delivered whole, timed
out, aborted on a hard failure) plus the unproven-geometry abandon, and each cleared the per-group
accumulators by hand, differently: the timeout and hard-failure exits did not clear
`late_join_head_missing_` (nor the gamma accumulator), so after a late-joined group timed out, the next
ordinary group finalized on member silence and lost its exact N on PHYSICAL_TAIL (found by an inventory
of the receiver's acquisition state, 2026-12-04). Now every exit calls
`StreamingDecoder::discardBurstGroupAccumulators()`, and arming a marker group clears the late-join flag
too. `reset()` also clears the PING-window and MC-DPSK-stage ring-position keys (the same stale-key
collision `truncation_hold_sync_pos_` was already guarded against).

## 2026-12-04 — dead receiver state removed

`SyncController`: the never-wired single-entry dispatch (`detect`, `reportFrameOutcome`,
`noteGroupBoundary`, `SyncDecision`, `SyncMode`, `mode()`, `isWarm()`, `kReacquireAfterMisses`) and the
fields only the test-only `reset()` wrote (`reset()` takes no arguments now); the frame-gap state
(`expected_frame_gap_samples_`, its setter on both classes and the snapshot field: nothing ever set a gap,
contiguous frames use the last frame's span). `StreamingDecoder`: `samples_since_sync_` (written, never
read), `mode_switch_write_pos_` (declared only). `ModemEngine::isTurnaroundActive` /
`getTurnaroundRemaining` (R22, no callers). The `ULTRA_LLR_NOISE_EMP_FLOOR` diagnostic (single-symbol
hard-decision LLR floor, measured net-negative 2026-06-12; R14's first item). No behaviour change.

## 2026-12-04 — R17: the tone-ACK diversity opt-out deleted

`ULTRA_TONE_ACK_DIVERSITY` (`toneAckDiversityEnabled`) is gone: a wideband tone ACK always carries the
second subband, a 500 Hz one never does (`toneDiversityFor(band)`). The backlog's wider scope (delete the
single-subband branches) is obsolete - the 500 Hz band plan runs them. No behaviour change under the
defaults.

## 2026-12-04 — R16: the Hilbert CFO pre-corrector deleted

Operator decision (2026-12-04): remove the rig-A/B baselines. The pre-corrector (`FrameDemodulator`,
`ULTRA_CFO_PRECORRECT`, off by default since 2026-11-08) is gone with its plumbing at every decode site
(classic, control-first, burst member, late-join, timing retries, sync recovery) and its pre-CFO
diagnostics field. With no pre-shift the demodulator's estimate is the frame's total CFO, so the
feedback API says so: `CFOTracker::ingestPilotCfo(measured, current, clamp_drift)` and
`signal_policy::combinePilotCFO(measured, reference, clamp_drift)`. Behaviour under the defaults is
unchanged (every site already passed pre-correction 0). Tests: full CTest, `StreamingSignalPolicy`
rewritten for the two-argument combine.

## 2026-12-04 — fast first CONNECT: one R1/2 codeword when the PONG shows margin (connect -3.4 / -6.9 s)

**What:** a handshake frame (CONNECT / CONNECT_ACK / NAK) is 36 bytes; the DBPSK frame carried them as two
R1/4 codewords (162 symbols wideband, 324 on 500 Hz). The FAST frame is the M-FSK handshake frame's single
R1/2 codeword on the same DBPSK carriers (half the symbols). `ULTRA_FAST_HANDSHAKE` (default 1 = auto, 0
off, 2 always): an initiator sends its FIRST CONNECT fast when the PONG read >= 6 dB in band
(`ModemEngine::fastHandshakeForFirstConnect`, the operator reading at the probe callback); retries stay
robust; a reply mirrors (`peer_handshake_fast_`). Every receiver tries it (the knob gates sending): a
disconnected MC-DPSK decoder whose first-codeword peek fails with payload energy waits ONE DBPSK codeword at
the handshake profile and tries the fast frame (`mc_handshake_fast_stage_`), then the 2-codeword frame.
INV-HANDSHAKE-FAST-001.
**Measured:** harness (PING first, AWGN, 10 seeds): the fast frame decodes down to -6 dB like the robust one
(robust 5/10 at -8, fast 0/10): ~1-2 dB, not the 4 dB a coding-budget estimate gave. GUI, fast forced: the
fast frame decoded at a PONG reading of -5 dB (wideband AWGN 0). GUI A/B auto vs off (same binary): wideband
connect 14.4 -> 11.0 s (AWGN 20, Moderate 15), 15.4 -> 12.0 s (Good 10, Good 15); 500 Hz 24.9 -> 18.0 s
(AWGN 20, Good 10); robust where the PONG read < 6 dB (wideband AWGN 10, Good 5, Good 10 s42; 500 Hz AWGN
0). Total session time equal or shorter in all 10 cases.
**Two defects the gate caught in the first drafts:** the fast stage was keyed on the handshake-profile
switch, which a wideband idle decoder (already DBPSK) never makes - the stage was dropped and the
2-codeword wait never came: no handshake at all with the knob on; and a CONNECTED listener staged too, so
after a lost fast CONNECT_ACK every CONNECT retry went unanswered (ITU Good 5). CTest `FastHandshake`
(fails on both drafts).
**Interop:** a receiver from before this change cannot read the fast frame: one CONNECT timeout, then the
robust retry (wideband 16-FSK).

## 2026-12-04 — 500 Hz works at its floor: PING verdict at the window, climb on frames, load-shed hold, anchored switches

A 500 Hz floor probe (GUI, 500 Hz IF filter, 2 KB) found the handshake decoding at AWGN -3 dB at the
first CONNECT while no data moved at 0 dB: four faults, each fixed on its own mechanism.
1. **BUG-PING-NOISE-VERDICT-AFTER-CW0** (streaming_ofdm_decode.cpp PATH1): the noise-relative PING verdict
   (`pingVerdictBeforeDecodeAllowed`) is taken at the PING window, not after the CW0 slice failed to
   decode - 3.4 s per side on 500 Hz, 1.6 s on wideband, below ~10 dB. INV-HANDSHAKE-002.
2. **BUG-NARROW-LATENT-CLIMB-ON-PRIOR** (connection_rate.cpp): on 500 Hz an upward command goes no higher
   than the rung the EVM window's measured frames rate reliable until that window decides (one rung until
   two groups); the latent prior (x 5.6 for any R1/4 pick) had commanded QPSK R2/3 after one group at
   AWGN 0 and -3 dB.
3. **BUG-LOADSHED-SKIPS-DESCRIPTOR-GROUP** (sync_controller.cpp, streaming_ofdm_decode.cpp): a consumed
   descriptor protects its group's anchor span from the real-time load-shed; a descriptor decoded ~6 s
   late (BUG-STRUCTURE-LOCK-STALE-GROUP-WAIT, open) had its group's chirp and first member shed, on every
   resend.
4. **BUG-NARROW-SWITCH-GROUP-COLD-MISS** (connection_arq.cpp `rateSwitchCarriesAnchor(target)`): a 500 Hz
   switch to a rung whose 50 %-FER point is below the cold-acquisition floor (3 dB) keeps the chirp+LTS
   group anchor under structure acquisition (wideband unchanged; anchoring every switch cost 6-7 % at
   AWGN 15/20).
An independent review of the diff caught three defects, fixed before the A/B's final round: the climb
ceiling allowed two rungs (`snapRungIndexUpToEnabled(cur)`), `StreamingDecoder::reset` left a stale
load-shed hold across ring epochs, and a station that keyed its own PING could take a call-collision
CONNECT for a PONG (`own_ping_keyed_`, both decode slots). The PING cursor park is clamped to live audio.
**GUI A/B, same seeds, before -> after (bps; two rounds, 6d60f851 binaries against the working tree):**
500 Hz AWGN -3 FAIL -> PASS 60, AWGN 0 FAIL -> PASS 160 (s43; s42 FAIL -> PASS 150 on the debug tree),
AWGN 3 140 -> 230 and 90 -> 210, AWGN 6 270 = 270, AWGN 10 330 = 330, Good 5 130 -> 140 and 150 -> 120,
Good 10 200 = 200 and 130 -> 220, Good 15 380 = 380, Moderate 20 490 -> 480; wideband (only the PING
timing differs) AWGN 3 220 -> 250 and 250 -> 170, Good 5 230 -> 220, 250 -> 320, 80 -> 180, Good 10
580 -> 600 and 1130 -> 1030, AWGN 20 3770 = 3770 - wideband low-SNR total 2740 -> 2770 (a shifted connect
moves every frame onto another noise and fade realization). Connect: 500 Hz AWGN 0 31.6 -> 24.9 s (both
sides' verdicts; with the collision guard the initiator keeps its CW0 wait), wideband AWGN 3 17.0 ->
14.4-15.4 s.
**Tests:** `StreamingMCDPSK` (noisy PING verdict latency), `SyncControllerPhase` (load-shed hold).

## 2026-12-04 — pilot fading statistics keyed by logical carrier (BUG-PILOT-TEMPORAL-CV-PER-SLOT)

**Broke:** the demodulator's pilot fading stats (frequency CV = spread of the per-position mean |H|,
temporal CV = each position's own spread over the frame) were keyed by pilot SLOT. Scattered pilots
rotate across carriers every symbol, so a static frequency-selective channel read as time variation: a
static two-path channel (1 ms) read time CV 0.29, the same as ITU Poor (0.29-0.49).
**Changed** (`channel_equalizer_pilot.cpp` `updatePilotFadingStats` / `computePilotFadingIndexFromStats`,
`demodulator_impl.hpp` `pilot_mag_count_`): accumulated per LOGICAL carrier with per-carrier counts; time
CV = unbiased spread of the carrier's own readings (>= 2); frequency noise term uses the mean 1/n.
**Reach:** the public fading index of every coherent rung is the LTS reading, DD tracking gates on a
one-symbol snapshot, the 500 Hz steadiness uses `carrier_motion.hpp` - unaffected. The only production
consumer, the static-notch corroboration of a far-off-timing single frame's fading sample, fired twice in
recent GUI logs (wideband Good 5) and was decided by its symbol-mean test both times: no throughput change.
**Test:** CTest `PilotFadingStats` (new): static two-path 30 dB time CV 0.019-0.029 (frequency 0.41), ITU
Poor median 0.41; with the old keying it fails (0.29).

## 2026-12-04 — wideband connect 17.0 -> 14.5 s: the early PING verdict reads silence in the signal band

**Broke:** INV-HANDSHAKE-002's early PING verdict (PATH1) tests the gap after the chirp's training for
silence with the RAW RMS ratio gap / training < 0.5. Through an unfiltered receive path (an SDR, a wide
sound-card path, the OTASim wideband default) broadband noise lifted a silent gap to 0.58-0.95 of the
training at 20 dB in-band SNR, so on wideband the early verdict essentially never fired and every PING
and PONG waited a codeword for PATH2 (~1.6 s at each end). 500 Hz sessions behind an IF filter read
0.11 and were unaffected.
**Fix:** silence passes on the raw ratio OR the same ratio through the signal-band FIR the decoder
already runs for PATH2 (`PingFrameDecision::inband_ratio`; a silent gap reads 1/sqrt(1 + SNR), a
payload at the training's level ~1). The early verdict is consulted only while a bare chirp is
plausible; after a PONG the full CONNECT is decoded first (INV-HALF-DUPLEX-REPLY-001).
**GUI** (2 KB, connect = auto-connect to CONNECTED): wideband AWGN 20 17.0 -> 14.5 s (two seeds),
Moderate 15 17.1 -> 14.5 s; Good 10 17.1 -> 17.0 (a peak-limited PING at dial 10 averages only a few dB
over the noise: in-band 0.555, PATH2 as before), AWGN 3 and Good 3 unchanged at 17.0 s; 500 Hz 24.9 /
25.0 unchanged; no CONNECT retry and no false PING anywhere. CTest `StreamingFramePolicy`.

## 2026-12-04 — each frame's Doppler prior from its own pilots (BUG-NARROW-ROBUST-DOPPLER-STILL-EVM)

**Broke:** the robust Wiener prior (1 Hz) is right for fading, but a 500 Hz carrier's pilots are 373 ms
apart, where 1 Hz Jakes calls them uncorrelated (J0(2.34) = 0.04): a still 500 Hz channel lost its time
averaging - dense frames ~1.5 dB lower EVM, 64QAM R2/3 never certified at AWGN 20 dB (790 -> 710 bps).
**Changed** (`ULTRA_WIENER_DOPPLER_EST`, default on, =0 off; receive-only): the smoothing pre-pass
(`prefillWienerPilots`) correlates each logical carrier's successive pilot readings; the real part of the
pooled complex lag-1 correlation (a residual-CFO rotation counts against it) is inverted through the
Jakes model at the actual revisit interval, x2 margin, bounded to [0.1, 1] Hz, as the frame's time
prior (`frame_doppler_prior_hz_`). Noise lowers the correlation, so a noisy frame keeps the robust prior.
A first try with a magnitude-only motion test (0.1 Hz on frames within a 1 dB dip) was blind to the
residual rotation: wideband AWGN 17 dB 16QAM R3/4 fell from 89 to 63 decoded frames - reverted.
**Measured.** measure_ack_fer (decoded of 100, robust -> estimate): wideband AWGN 17 16QAM R3/4 89 / 89,
Poor 15 QPSK R1/2 88 / 88, Moderate 18 16QAM R2/3 41 / 41, Good 10 QPSK R2/3 50 / 50, Good 14 QPSK R3/4
74 / 74; 500 Hz Moderate 22 16QAM R3/4 92 / 93, Good 16 8PSK 94 / 94, Good 12 QPSK R3/4 89 / 90; 500 Hz
AWGN 20 32QAM frame EVM 19.4 -> 20.3 dB. GUI (same binary): 500 Hz AWGN 20 710 -> 800 (64QAM R2/3), AWGN
15 700 = 700, Moderate 20 480 = 480, Good 15 440 -> 410; wideband Poor 15 770 -> 760, Moderate 20 2330 =
2330, AWGN 20 3770 = 3770, Good 10 1420 -> 1320 (the same case ran 1300-1420 on the old prior; decoding
on Good is identical). CTest `WienerSmoothing` (estimate off/on: AWGN 20 15.35 -> 15.46 dB, Moderate 30
14.57 -> 14.59).

## 2026-12-04 — measured, no change: the wideband Moderate OFDM entry floor (14 dB)

With the new estimator (two-sided smoothing, robust priors) wideband ITU Moderate decodes OFDM QPSK
R1/4 82 / 93 / 97 of 100 frames at 8 / 10 / 12 dB (QPSK R1/2 46 / 72 / 87; measure_ack_fer), well under the
14 dB class floor. GUI, same binary, 4 KB, a session started on MC-DPSK (the floor's choice) against one
started on OFDM: Moderate 8 390 / 430 and 390 / 400, 10 630 / 620 and 490 / 430, 12 610 / 620 and 750 /
810 bps - 3260 against 3310 over six cases. The waveform follow already crosses a Moderate session to
OFDM after its first MC-DPSK burst; the floor moves at most that one burst. Not changed.

## 2026-12-04 — Wiener priors matched to the ITU channels (BUG-WIENER-PRIOR-TOO-NARROW); 500 Hz steadiness also within the frame

**Broke.** The channel estimator's correlation model (uniform delay profile, sinc(pi df T); Jakes
Doppler) defaulted to 1 ms / 0.5 Hz and switched to 0.5 ms / 0.1 Hz on a confident Good verdict. ITU-R
F.1487 channels are two equal paths tau apart, cos(pi df tau): a uniform profile must be ~sqrt(3) tau wide
to match, so the priors were too narrow for every ITU channel - a smoothing bias no averaging recovers.
Wideband Poor 15 dB decoded 46 of 100 QPSK R1/2 frames.

**Changed.**
- Robust default 2 ms / 1 Hz (ITU Poor, the harshest supported channel; the wideband CP is 2 ms).
- Per frame, when its LTS frequency-selectivity reading shows no Moderate/Poor ripple (FLAT_OR_GOOD /
  GOOD; wideband only - the 500 Hz grid gives no reading), 1 ms (`frame_delay_prior_s_`): static
  channels keep their averaging (the all-2 ms prior cost 0.2 dB of usable SNR on AWGN and failed
  `EVMSnrCalibration` at 16QAM 20 dB, -2.0 dB).
- The confident-Good override 0.1 Hz / 1 ms (was 0.5 ms; two-path MSE 0.020 -> 0.008).
- 500 Hz steadiness also WITHIN the frame: the robust prior smoothed ITU Moderate's frame-average EVMs
  into the across-frame bound (0.5 dB) and opened the dense rungs on a 0.5 Hz fade (GUI Moderate 20:
  16QAM R2/3, two ACK timeouts, 490 -> 380). The receiver now also requires the last three groups'
  frames to show no channel motion beyond a 1 dB dip (motion <= 0.109 = 1 - 10^(-1/20),
  `connection_policy::withinFrameSteady`). The measure (`ofdm/carrier_motion.hpp`,
  `getLastPilotTemporalAutocov`): each LOGICAL carrier's CENTRED lag-1 autocovariance of its successive
  pilot magnitudes over the frame (first and last readings kept: the uncentred form leaves an edge term
  as large as the motion on ~12 readings), normalized and power-weighted across carriers; motion =
  sqrt(max(0, .)). A moving channel contributes its |H|
  variance times its lag-1 correlation (readings a pilot revisit apart, 0.37 s on 500 Hz); noise,
  peak-control clipping and an IF filter's intersymbol interference are white symbol to symbol and
  contribute nothing - no noise model. Plumbed per frame decoder -> ModemEngine -> shared binding ->
  `Connection::setBurstFrameTemporalCvs`; the fading index's temporal CV is untouched. Three measures
  failed first on the GUI's filtered, clipped frames (AWGN 20 never read steady: 790 -> 500): the
  global 0.25/SNR noise correction, a per-carrier LTS-noise correction, and an EVM-based one - all three
  read the frame per pilot SLOT, and scattered pilots rotate across carriers, so behind a 500 Hz IF
  filter a static channel's edge/centre |H| difference read as ~0.10 of motion
  (BUG-PILOT-TEMPORAL-CV-PER-SLOT, the fading index keeps it). Measured (measure_ack_fer, 500 Hz,
  motion): AWGN 9-20 dB max 0.035 (median 0); ITU Good 12-20 dB median 0.28-0.32; Moderate 14-20 dB
  min 0.20, median 0.35-0.37; Poor 20 dB median 0.22. CTest `CarrierMotion` (static band behind a
  500 Hz filter shape at 12/20 dB below the bound; 0.25/0.5 Hz swings above it every frame).

**Measured.** measure_ack_fer (100 frames a point, old -> new): wideband Poor 15 QPSK R1/2 46 -> 88,
Moderate 18 16QAM R2/3 25 -> 41, Good 14 QPSK R3/4 72 -> 74, AWGN 17 16QAM R3/4 85 -> 89; 500 Hz
Moderate 22 16QAM R3/4 78 -> 92. GUI (all-2 ms prior, same binary): wideband Poor 15 460 -> 1090 and
390 -> 630, Moderate 20 1890 -> 2330 and 2190 -> 2250, Good 10 1300 -> 1330, AWGN 20 3770 = 3770; 500 Hz
Moderate 20 450 -> 480 and 400 -> 540, Good 15 390 -> 350, AWGN 15 700 = 700. GUI (per-frame prior vs
old): wideband Poor 15 650 -> 900 and 380 -> 1040 (21 ACK timeouts -> 0), Moderate 20 1980 -> 2270, Good 10
1310 -> 1350, AWGN 20 3780 = 3780. 500 Hz with the within-frame steadiness (old prior -> new prior +
steadiness): AWGN 20 790 -> 710 (steady both; 64QAM R2/3 not certified, BUG-NARROW-ROBUST-DOPPLER-
STILL-EVM), AWGN 15 700 = 700, AWGN 10 570 = 570 (steady both), Moderate 20 490 -> 440 / 470 -> 490, Good
20 480 = 480, Good 15 380 -> 350 (never steady). CTest `WienerInterpolator` (two-path MSE
per prior), `EVMSnrCalibration` (AWGN 16QAM 20 dB -1.9 dB; ITU Good 16.1 dB, was 15.9),
`ConnectionPolicy` (within-frame bound).

## 2026-12-03 (late night) — 500 Hz handshake timers priced the 9.3 s narrowband CONNECT as a 5 s wideband one (BUG-NARROW-HANDSHAKE-AIRTIME-MODEL)

**Broke:** `Connection::connectControlFrameAirtimeMs` built the CONNECT from the default 8-carrier
profile and the wideband 1.2 s preamble on every session; a 500 Hz CONNECT is 4 carriers and a 2.2 s
preamble, 9.3 s. The initiator's CONNECT_ACK wait (4 x 5.05 s + jitter) ended ~0.8 s after a prompt
ACK, and listen-before-talk watched half a CONNECT.
**Fix:** narrowband sessions (forced or heard) price the narrowband preset (constants test-pinned to
`mc_dpsk_presets::narrowband()`; `mcDpskBurstAirtimeMs` takes the preamble). INV-HANDSHAKE-001 extended.
**Tests:** `ConnectionAdaptive` (wideband 5.05 s, forced and heard narrowband 9.5 s, retry >= 4 x 9.3 s),
`ConnectionPolicy` (preset pin).

**Also measured (no change):** the 500 Hz fading ceiling opened again WITH two-sided smoothing (GUI,
8 KB): Good 20 500 -> 530 and 480 -> 590, Good 15 480 -> 390 and 350 -> 330, Moderate 20 480 -> 310 and
490 -> 480, Moderate 15 420 -> 210 (14 ACK timeouts), Good 10 270 -> 280 - the climb-only rule cannot come back from a dense rung that loses more than 8PSK did; the
ceiling stays (a probe-and-revert climb on fading is the open idea). More Wiener time observations (6, 8
instead of 4) decode fewer frames (500 Hz Moderate 16QAM 78 -> 70 -> 64 of 100); the residual frame CFO
is not the Moderate 16QAM limit (78/100 at 7.3 Hz and at 0 Hz).

## 2026-12-03 (night) — two-sided Wiener pilot interpolation: each cell estimated between pilots, not predicted past them (both bandwidths)

**Why.** The separable Wiener estimator interpolates each carrier in time from its pilot history, then
across frequency. The history held only the pilots of symbols already equalized, so every data cell's
estimate was a PREDICTION from the past: on a 500 Hz frame a carrier's last pilot is up to 7 x 46.7 =
327 ms old, a full correlation time at ITU Moderate's 0.5 Hz Doppler (the 500 Hz report's leading
hypothesis for the Moderate 16QAM floor). A frame is decoded only once it is whole, so its later pilots
are already in hand.

**Changed** (`ULTRA_WIENER_SMOOTHING`, default on, =0 off; receive-only, not lockstep):
`OFDMDemodulator::Impl::prefillWienerPilots` runs before `processPresynced`'s data loop: every symbol's
pilot LS ratio enters the history at its symbol index (the observation `updateChannelEstimate` stores,
on the same noise normalization), and the mixer and CFO phase are restored for the equalizing pass.
`estimate1D` already takes the nearest observations by distance, so each cell now interpolates between
pilots on both sides. The history holds a whole frame per carrier while it is on (64, was 6), and the
equalizing pass replaces a pre-filled observation instead of counting it twice. The knob lives in
`ofdm/wiener_smoothing.hpp` with a test override.

**Measured.** `measure_ack_fer` (100 frames a point, same seeds): 500 Hz Moderate 22 dB 16QAM R3/4 FER
42 -> 22 %, Moderate 18 8PSK R2/3 12 -> 7 %, Good 16 8PSK R2/3 9 -> 7 %; wideband Poor 15 QPSK R1/2
68 -> 54 %. GUI A/B (same binary, knob only): wideband Poor 15 380 -> 620 and 370 -> 500 (ACK timeouts
16 -> 4), Good 10 1040 -> 1350 and 1100 -> 1050, Moderate 20 1730 -> 1890 (fading total +17 %); 500 Hz
Moderate 20 440 -> 480 and 450 -> 490, Good 15 480 -> 480 and 350 -> 380, Good 10 280 -> 280; AWGN
controls 700 -> 700 (500 Hz) and 3560 -> 3460 (wideband: the frame EVM rose 0.4 dB and the session
climbed to 32QAM R2/3 instead of 16QAM R3/4, 2 s slower on a 16 KB file). Decode lag unchanged.
CTest `WienerSmoothing`: frame EVM +1.07 dB on ITU Poor 30 dB, +0.93 dB on Moderate, +0.15 dB on AWGN.

## 2026-12-03 (night) — measure_ack_fer synced no 500 Hz frame since the chirp-less default

**Broke:** `ULTRA_NARROW_CHIRPLESS` (default on since 799ef62e) makes a connected 500 Hz receiver look for
an expected full anchor with the frame-structure detector, built for group starts (descriptor or marker).
`measure_ack_fer` sends standalone chirp-anchored frames (`data4_full`) and expects a full anchor: on 500 Hz
it synced none (AWGN 22 dB 16QAM R3/4: 0/6; 5/6 with `ULTRA_NARROW_CHIRPLESS=0`). Production was not
affected - a chirp-anchored 500 Hz group is announced by its descriptor, which switches the search to the
chirp (`SyncController::announced_chirp_anchor_`).

**Fix:** `StreamingDecoder::announceChirpAnchorOnce()` sets that flag the way a decoded descriptor does;
the tool calls it with every expected full anchor (the wideband ignores it). 500 Hz `data4_full` syncs
again (AWGN 22 5/6, the same as chirp-less off). Reminder for every tool and harness: a default flip in
the receive path is checked against the tools that drive it, not only the GUI gate.

## 2026-12-03 (night) — 500 Hz on a steady channel: dense rungs (16QAM-64QAM) and descriptor-less bursts; climbs no longer refused in a file's second half

**Why.** At 500 Hz the 8PSK R2/3 ceiling holds a clean link to ~540 bps (file level), ~690 bps steady
state. Above 8PSK the ungated climb gained 26-37 % on AWGN and lost 9-41 % on ITU Good (report §7e): a
500 Hz channel fades FLAT, so a dense rung's frames die together in a fade. The ceiling has to know
whether the channel holds still.

**Changed.**
- *Steadiness, measured* (`EvmRateSelector::steadyChannel`): the window's frame EVMs, each constellation
  about its own mean, pooled, within `steadyEvmSpreadBoundDb` = 5 x 4.34/sqrt(data cells) dB (~0.5 dB:
  the estimate's own scatter is 0.10 dB at 1728 cells), over at least three groups, the last two clean.
  Measured spread: AWGN 0.09-0.17 dB; Good/Moderate 1.0-2.8 dB.
- *Dynamic ceiling* (`connection_policy::narrowRungCap(steady)`): 8PSK R2/3 while the channel fades, the
  whole ladder (64QAM R3/4) while it holds still, applied after the climb-only rule.
  `ULTRA_NARROW_RUNG_CAP` still overrides.
- *Dense frames keep the 8PSK frame's airtime* (`recommendCWCount`, 500 Hz): 16QAM 11, 32QAM 13, 64QAM
  16 codewords; two frames per burst from 8 codewords up (`narrowOFDMBurstFrames`).
- *Descriptor-less steady bursts* (`ULTRA_NARROW_DESC_SKIP`, default on, =0 off): the receiver reports
  its steadiness on its ACK as the reserved drive advisory (`kDriveAdvisorySteadyHold` = 3; every station
  treats it as hold), and the sender omits the 1.07 s descriptor of a chirp-less burst at the geometry its
  last descriptor declared while the peer reports steady (`kAnchorFlagSteadyDelivery` ->
  `BurstAnchorOptions::steady_delivery`). Negotiated: a station without this code never reports steady.
- *Fix, BUG-NARROW-CLIMB-TAIL-HOLD-WIDE-GROUP:* the climb's tail hold priced a 500 Hz target group with
  the wideband budget (10 frames) and refused every 500 Hz climb once fewer than 10 frames remained.

**Gate design, measured.** The sender's own clean streak as the skip gate lost on every fading case
(Good 15 440 -> 320 / 480 -> 390 / 440 -> 280, Moderate 20 380 -> 280 / 490 -> 250, Good 10 260 ->
210; 4-10 ACK timeouts per run): a descriptor-less group is lost whole far more often than a descriptor'd
one on fading (BUG-NARROW-DESCLESS-ACQ-FADING, open). The steadiness gate on the first build closed the
ceiling one group after each climb (the incumbent's frames alone were judged): pooled per constellation.

**GUI A/B** (500 Hz IF filter, 8 KB, OFF = main, ON = this change):
AWGN 20 s42 500 -> 700 (16QAM R3/4 -> 32QAM R2/3), AWGN 15 s43 500 -> 700, s44 500 -> 700 (16QAM R3/4),
AWGN 10 s44 460 -> 570 (8PSK -> 16QAM R2/3); ITU Good 15 s44 480 -> 480, s46 410 -> 410, Good 20 s44
490 -> 490, Moderate 20 s43 390 -> 400 (the receiver never reported steady: no skip, ceiling shut).
0 ACK timeouts in every ON run. At 32QAM R2/3 a round carries 2 x ~690 B in 10.1 s: ~1090 bps steady
state. (Corrected: the gate's goodput runs from CONNECTED to the transfer's end; an 8 KB transfer
reads 700 because it spends three groups at 8PSK R2/3 before the receiver can call the channel steady and
then climbs through 16QAM R3/4. A 24 KB transfer read 950.)

## 2026-12-03 (evening) — 500 Hz bursts without the 1.2 s chirp anchor (ULTRA_NARROW_CHIRPLESS, default on)

**Overhead measured** (GUI, 8PSK R2/3, 2 x 8-codeword frames): a 500 Hz round was ~12.9 s for 9.0 s of
payload: chirp anchor 1.20 s (two 500 ms sweeps every burst), descriptor 1.07 s, frame LTS 0.19 s, tone ACK
and turnarounds ~1.6 s - 69 % payload. The wideband dropped the per-burst chirp on 2026-11-09 (structure
acquisition); the 500 Hz path kept it because "its detector is wideband-only".

**Changed:** the chi frame-structure detector builds its templates from the waveform's own geometry
(FFT, carriers, pilot pattern), so it runs on the 2048/21 grid as is. `sync::narrowStructureAcquisition
Enabled()` (`ULTRA_NARROW_CHIRPLESS`, default on, =0 off; needs `ULTRA_BURST_ACQ=structure`) lets the
encoder's reactive gate send warm 500 Hz descriptors chirp-less (`chirp_skip_allowed`) and the receiver run
the structure search on 500 Hz group starts (`structure_span`). One fix the first A/B needed: a descriptor
that announces a full chirp for its data group (a resend, a switch) left the receiver running the structure
detector, which missed the first frame behind the chirp; the resend group completed after the sender's
timeout, three times in a row (Good 10 dB). `SyncController::announced_chirp_anchor_` makes a 500 Hz
receiver search that chirp.

**Verification:** a 500 Hz round 12.9 -> 11.4 s (9 of 11 bursts chirp-less at Good 20). GUI A/B, same
binary both arms, 8 KB, 500 Hz IF filter, off -> on: AWGN 10 430 -> 460, AWGN 20 460 -> 500, Good 10 230 ->
260 and 350 -> 370, Good 15 410 -> 440, 400 -> 480 and 380 -> 440, Good 20 460 -> 490, Moderate 15 210 ->
250, Moderate 20 310 -> 390 and 380 -> 490: 4020 -> 4570 bps (+14 %), every case up. At Good 10 dB 2 of 9
chirp-less starts were missed and resent with the chirp (few known cells on 21 carriers). Wideband
unchanged (its paths are untouched). CTest 138/138. (Process note: one case of the first A/B overlapped a
rebuild in its tree; it was rerun on the final build.)

## 2026-12-03 (afternoon) — GUI: a Bandwidth selector (2.8 kHz / 500 Hz) on the main screen

**Before:** a 500 Hz QSO was reached only through Settings -> Expert -> Forced Waveform -> "OFDM Narrow",
under "Leave as AUTO if you are unsure", with the hint "Narrow=low SNR" (wrong: below the OFDM floor the
wideband MC-DPSK rungs are the robust choice; 500 Hz is for a narrow channel - a crowded band or a narrow
IF filter).

**Changed:** `App::applyBandwidthSelection` and a "2.8 kHz / 500 Hz" combo at the start of the Connect
row (disabled outside DISCONNECTED; tooltip). The same mapping as the TNC's `BW` command
(`TNCBridge::waveformForBandwidth`): 500 Hz requests OFDM_NARROW (narrowband handshake chirps,
`ModemEngine::setNarrowbandControl`), 2.8 kHz (the wideband OFDM occupies 140-2906 Hz; it was first
labelled 2.3 kHz) returns a 500 Hz request to AUTO and leaves an
Expert-forced OFDM / DPSK alone; stored as the existing `forced_waveform` setting, so the Expert tab shows
the same choice. The answering station needs no setting (dual-listen follows the chirp it hears). The
waveform is shown as "OFDM 500 Hz" (status, [WAVEFORM] log line, Expert list); the Expert hint reads
"OFDM=wideband, 500 Hz=narrow channel (main-screen Bandwidth), DPSK=low SNR".

**Verification:** build; hermetic `ultra_gui --screenshot` with `forced_waveform=6` shows "500 Hz" in the
Connect row; the click path calls the same `setPreferredMode` / `setNarrowbandControl` the Expert setting
and every 500 Hz GUI A/B (ULTRA_FORCE_WAVEFORM) use. CTest 138/138.

## 2026-12-03 (afternoon) — 500 Hz AWGN connect pick reads the physical SNR when the handshake reading is distortion-capped (BUG-NARROW-CONNECT-PICK-SCATTER)

**Broken:** behind a 500 Hz receive IF filter the 4-carrier 500 Hz handshake's phase-based SNR readings
are distortion-capped (the filter breaks the carriers' orthogonality): GUI data-aided 4.6 / 9.3 / 14.1 dB
at dial 10 / 15 / 20, physical power ratio 12.8 / 17.7 / 21.2. On an AWGN-class reading the connect pick
used the capped reading as is: QPSK R1/4 at dial 10, QPSK R1/2-R3/4 at dial 20.

**Changed:** `connection_policy::connectSelectionSnrDb` (AWGN branch) returns the physical mean when the
reading is more than kPhysicalEntryCapMarginDb + kDataAidedAwgnToleranceDb (3 dB, the two estimators'
error budgets) below it and the physical readings hold still (n >= 2, spread <= 2 dB): every phase-based
reading only adds error, so it is a lower bound, and the physical ratio measures the channel the OFDM
data (cyclic prefix, per-carrier equalization) sees. The connect-time callers pass the physical ring's
spread; the waveform follow's pick passes none (rule off). Fading-class readings are unchanged.

**Verification:** CTest `ConnectionPolicy` (the rule, its steadiness gate, no-evidence and fade-read-as-
AWGN cases), `WaveformFollow` (a crest snapshot does not lift a follow's AWGN reading). GUI, 8 KB, 500 Hz
IF filter: dial 10 pick QPSK R3/4 (was R1/4), dial 15 8PSK R2/3 (was QPSK R2/3), dial 20 8PSK R2/3 x 2;
430-460 bps. Wideband AWGN 3 / 10 / 20 and Good 10: 370 / 1890 / 3890 / 1210 bps, the rule never fired.
Also measured today, on main a5ee1796: climbing above 8PSK R2/3 (`ULTRA_NARROW_RUNG_CAP=12`) +26-37 % on
AWGN, -9..-41 % on Good (report §7e) - the cap stays.

## 2026-12-03 — 500 Hz: two 8-codeword frames per burst; climb-only rate adaptation on by default; lone frames no longer stall or deadlock

**What was broken / measured.**
1. **500 Hz frames were short codewords.** A narrowband burst was 4 frames of 4 codewords, each frame
   one 2592-bit turbo codeword with its own 2 LTS symbols - a cap from an LDPC-era sim A/B. Measured on
   today's turbo frames (`measure_ack_fer --waveform narrow --frame-cw 4|8|16 --cp medium`, production
   TX, 7.3 Hz, frame 0 of each run dropped): longer frames decode ~1-1.5 dB lower on AWGN (64QAM R2/3 at
   15 dB 83 / 12 / 0 % FER at 4 / 8 / 16 codewords; 32QAM R2/3 at 12 dB 100 / 62 / 4 %) and lose fewer
   frames on ITU Good at every SNR (8PSK R2/3 at 14 dB 23 / 10 / 8 %; 16QAM R3/4 at 18 dB 31 / 23 / 21 %;
   32QAM R2/3 at 22 dB 27 / 19 %): a longer codeword averages over more of the fade.
2. **BUG-SWITCH-SINGLETON-NO-DESCRIPTOR (P1, with `ULTRA_NARROW_RATE_ADAPT=1`).** A receiver-commanded
   rung switch committed on a burst the selective-repeat window cut to one frame (three of four
   acknowledged, same R2/3 payload so no regrid); a one-frame burst carries no descriptor, the peer
   decoded every resend at its old rung, and the transfer delivered nothing for 14 minutes.
3. **The rate adaptation's link model was the wideband one** (BUG-NARROW-NO-ADAPT): re-measured on 500 Hz
   frames, every rung on ITU Good, the FER slope is 0.29 /dB against the wideband 0.41 - a flat fade is
   an outage. And the EVM window demoted on ONE 500 Hz group, which is one fade realization.

**What changed.**
- `connection_policy::kNarrowOFDMFrameCodewords` = 8 (`recommendCWCount` narrow branch),
  `narrowOFDMBurstFrames(cw)` = 16 / cw (2): the burst keeps its 16 codewords and its airtime
  (`prepareUnifiedBurstWindow` and the timeout-repair cap now bound a 500 Hz key-down to it, as the
  airtime budget does on wideband); the selective-repeat window is two bursts
  (`narrowOFDMArqWindowFrames`, 4), so a round's holes ride the next burst with new frames - with the
  window equal to the burst, one lost base frame left the next round a lone frame (GUI Moderate 20:
  7 padded lone rounds, 310 -> 250 bps). The rate selector prices one burst per cycle.
- `Connection::rung_switch_unconfirmed_`: set at `commitLocalModeSwitch`, cleared by the first ACK with
  progress for a burst sent after it (`noteArqRoundOutcome`, `noteRungSwitchBurstEgress`); meanwhile a
  one-frame data burst is padded to two so the descriptor rides it
  (`connection_policy::unconfirmedRungSingletonCarriesDescriptor`, both the flush and the RTO path;
  every OFDM burst transport).
- `LatentLinkGeometry` + `latentNarrowThetaForRung` / `kLatentSlopePerDbNarrow` (500 Hz table, 6 seeds x
  16 frames x 15 SNRs per rung), selected at the seed for an OFDM_NARROW session;
  `EvmRateSelector::setFlatFadingLink` / `demotionReady`: on a 500 Hz link the window demotes against
  the posterior only with two groups in it. Wideband unchanged.
- `connection_policy::flatFadingRungCommand`: on a flat-fading (500 Hz) link the receiver's command
  goes below the incumbent only when the EVM window (two groups) predicts the incumbent dead;
  climbs pass (they rest on the decoded frames' EVM, which a receive IF filter does not distort).
- **BUG-NARROW-SINGLETON-RESEND-UNANSWERED (P1):** a lone 500 Hz data frame (full anchor, no descriptor)
  reached a warm receiver as a group-start marker and was abandoned unanswered: 60-77 s stalls (GUI Good
  15 fixed rung 150 against 400 bps; Moderate 15 70 s on one frame). Every 500 Hz lone data frame now
  leaves as a two-frame group with the pad frame (`appendSilentSingletonDescriptorPad`), and the
  after-silence pad (`silentSingletonCarriesDescriptor`) covers every OFDM burst transport (500 Hz: the
  bottom rung too, no down-crossing there).
- **`ULTRA_NARROW_RATE_ADAPT` default ON, climb-only.** Before the climb-only rule, with all of the above, the GUI A/B (6 KB, `--rx-filter
  1250-1750`) gains on AWGN, where the connect pick is wrong (+29 %, +104 %, +45 %), and loses on fading
  (Good 20 -7 %, Moderate 15 -16 %, Moderate 20 -32 %): on a flat-fading 500 Hz channel a lower rung
  loses as many frames (Moderate 20: 42 frames sent for the file in both arms) on slower frames.
  Climb-only (same binary both arms, 2 x 8 frames, 6 KB): the 7 fading cases that start on 8PSK R2/3
  2650 -> 2660 bps (no switch, identical by construction); AWGN 10 90 -> 290, AWGN 15 300 -> 430, AWGN 20
  rescued from QPSK R1/2 and R1/4 picks; two no-switch cases swung either way on the lone-frame stall above.
- `tools/sc_narrow_bench` unchanged; report `docs/NARROWBAND_500HZ_2026_12_02.md` §5 and §7.

**Verification.** CTest 138/138 (`LatentRateController`: the GUI's Good 15 trace replays the wideband
model's demotion exactly and holds 8PSK R2/3 on the 500 Hz one; `EvmRateSelector`; `ConnectionPolicy`:
the burst keeps 16 codewords at any frame size, the unconfirmed-rung singleton rule, the flat-fading
climb-only rule). GUI frame-structure A/B (fixed rung, 6 KB, 500 Hz IF filter, 4 x 4 -> 2 x 8, same-start
pairs): Good 15/20 2010 -> 2110 bps (5 pairs), Good 10 220 -> 290, Moderate 20 680 -> 770 (2 pairs),
Moderate 15 270 -> 210, AWGN 10/15 460 -> 420 (6 KB quantization: 8 bursts against 9); total +4.4 %
(report §7b). Final GUI A/B, one binary, 8 KB (report §7d): the old shape (4 x 4, window = burst, fixed
rung) against the shipped defaults (2 x 8, window = two bursts, climb-only, lone frames padded) on 8
cases 2490 -> 3000 bps (+20 %); AWGN 10 110 -> 420 (climb from the filter-capped QPSK R1/4 pick).

## 2026-12-02 (night) — 500 Hz: narrowband peak control and rate adaptation behind switches, measurement fixes, single-carrier verdict

**What broke / what was found** (docs/NARROWBAND_500HZ_2026_12_02.md has the numbers):
- Narrowband OFDM data keyed down linear at an 11.8-12.7 dB crest: `applyPeakControl` clipped wideband
  only (BUG-NARROW-NO-PEAK-CONTROL). At equal peak, AWGN 10 dB, every 8PSK R2/3 / 16QAM R3/4 frame
  failed to sync linear; clipped 29/30 and 25/30 decoded.
- A narrowband session kept the rung of one noisy CONNECT reading for the whole QSO
  (BUG-NARROW-NO-ADAPT, BUG-NARROW-CONNECT-PICK-SCATTER).
- Narrowband pilots revisit each carrier every 373 ms (the wideband per-rung spacing on 46.7 ms
  symbols; BUG-NARROW-PILOT-REVISIT): Moderate 26 dB 16QAM R3/4 53 % FER at spacing 8, 23 % at 5.
- Two measurement bugs in `measure_ack_fer`: `SimulatedChannel` re-leveled every burst to the
  reference AVERAGE level, undoing `--tx-peak` (every waveform scored at the same average power,
  crest invisible); and `--preroll-ms` on a fading channel fed digital silence (fading models add
  noise only to what is transmitted), so the decoder read a zero noise floor (Moderate 26 dB 16QAM
  R3/4: 0/12 decoded with the pre-roll, 7/12 without). With real noise ahead of it, a STANDALONE light
  frame (`data4_light`) on a fading channel mislocks its blind light-LTS search when the LTS sits in a
  fade (wideband Good 20 dB 16QAM R2/3: 3 % FER after silence, 50 % after 200 ms of noise; full-
  preamble frames 13 % -> 7 %; AWGN unaffected): without noise, `data4_light` on fading was being synced
  on the onset of energy after digital silence, a cue no radio gets. Production slices burst members
  at the descriptor's stride, so neither is its sync; for frame-decode performance on fading use
  `data4_full --preroll-ms 200` and price the light-frame airtime.

**What changed.**
- Narrowband peak control, DEFAULT ON (`ULTRA_NARROW_PEAK_CONTROL=0` off): the production per-rung clip
  on OFDM_NARROW bursts and single frames, on the narrowband band (`peak_control::narrowbandEnabled`,
  `ModemEngine`). GUI A/B, 11 cases, adaptation on both arms (off -> on bps): AWGN 6 250 -> 390, Good 10
  150 -> 240, Moderate 15 190 -> 270, Moderate 20 270 -> 340, Good 20 350 -> 410, Good 15 230 -> 260 and
  290 -> 290, AWGN 10 360 -> 390 and 400 -> 390, AWGN 15 450 -> 440, AWGN 20 400 -> 390 (those four
  sit at the 8PSK R2/3 cap in both arms); +14 % total.
- `ULTRA_NARROW_RATE_ADAPT=1` (default off): the command is capped at 8PSK R2/3, the narrowband
  ladder's top (the wideband thresholds commanded 64QAM R3/4 at AWGN 20 and lost the groups).
- `turbo::DecodeOptions::want_air_posterior`: every air bit's a-posteriori LLR (systematic, parity and
  tail, with a final decoder-1 half-iteration); off on every production call. CTest `TurboCodec`.
- `measure_ack_fer`: `--tx-peak P` (peak-limited TX; turns the channel's average re-leveling off),
  `--peak-control` (the production clip), the pre-roll goes through fading models as silence,
  `MEASURE_PRINT_FRAME_LEN=1` prints the frame's airtime and crest.
- `tools/sc_narrow_bench`: the single-carrier prototype grew a Kalman tap tracker (the λ<1 RLS wound up
  on the T/2 null band), a unique-word LS re-anchor, a chi-square innovation reset and an iterative
  receiver on the turbo posterior; `std::popcount` (MSVC).

**Verdict on the single carrier** (equal peak, 30 frames per point): OFDM with the clip wins or ties on
AWGN 10-26 dB and on Good 8-26 dB (Good 18 dB 1004 vs 607 bps), and is even on Moderate from 14 dB; no
case for a new PHY. Narrowband OFDM carries 386 data symbols/s in 492 Hz against the single carrier's
333 in 480 Hz, clipped it has the lower crest (7.7 vs 8.1 dB), and its pilots do not depend on decisions
in a flat fade (genie decisions took the single carrier from 81 % to 6 % FER on Moderate 14 dB).

**Verification.** GUI A/B narrowband rate adaptation (same binary both arms, 6 KB, `--rx-filter
1250-1750`, off -> on bps): AWGN 20 380 -> 460 and 260 -> 440, AWGN 15 110 -> 450, AWGN 10 110 -> 400,
Moderate 20 240 -> 330, Good 20 340 -> 320 and 360 -> 360, Good 15 370 -> 230 (one faded first group
dropped the wideband-anchored controller three rungs). ctest TurboCodec.

---

## 2026-12-02 — Low-SNR fading: a faded group start is decoded again after a session's first 50 s (BUG-POSITION-GATE-RING-VS-ABS); fading tone ACKs by expected airtime; narrowband rate adaptation behind a switch; single-carrier 500 Hz bench

**What broke.** At ITU Good 3-5 dB an 8 KB transfer took 5-15 minutes, most of it waiting out
retransmission timeouts: of 83 timed-out rounds in eight runs the receiver had seen the burst in 69
(83 %). The pattern: the burst descriptor decodes (`Burst descriptor RX: group=4`), the data group's
light LTS sits in a fade (`warm-sync: no LTS in narrow expected window`), and the group is
abandoned - no frames, no ACK, a 16 s RTO. The decoder has the fallback for exactly this (the WARM
position gate: process the predicted frame and let the code decide), but it never fired after the
first 50 s of a session: `searchForSync` passed `detectConnectedLightSync` the search window's RING
position while the gate compares it with `next_expected_frame_sample_`, an ABSOLUTE count. They agree
until the 2.4 M-sample ring first wraps; in ~600 gate logs the gate never fired past absolute sample
2,228,119. Separately, the tone ACK's fading column kept the 200 ms rung (a 6.8 s ACK, as long as the
data burst) up to a 2 dB reading although it bought no reliability there (gate history, Good 0-2 dB:
200 ms lost 8 % of 207 ACKs, 100 ms 10 % of 83).

**What changed.**
- `StreamingDecoder::searchForSync` passes `search_start_abs` (the controller API names it
  `search_start_abs`); CTest `SyncControllerPhase` pins the gate at a session's 500th second.
- Tone ACK fading column below the 12 ms rung by expected airtime, cost = T + P_loss x RTO, from a
  new `measure_ack_staircase` run (100 trials per cell, 7.3 Hz CFO with the monitor's prior, worst of
  Good/Moderate) at C = 12-20 s: 25 ms from +4 dB, 50 ms from 0 dB, 100 ms from -4 dB, 200 ms below
  (`kAck25/50/100msFadingFromDb`; was 6 / 4 / 2 dB). The 12 ms edge keeps its GUI tuning.
- Diagnostics: the staircase log line carries the pick, the modelled and the anchor caps, the time
  since the group anchor and the sender's resend; a delivered group logs its decode lag.
- Narrowband rate adaptation (BUG-NARROW-NO-ADAPT) implemented behind `ULTRA_NARROW_RATE_ADAPT=1`,
  default off: `Connection::ofdmRateLadderActive` opens the receiver authority, the sender's obey, the
  descriptor switch and its adoption to OFDM_NARROW; `latentRateCandidateGeometryFor` prices
  narrowband rungs with narrowband timing (`kNarrowOFDMBurstFrames`).
- `tools/sc_narrow_bench` (new, bench only): a single-carrier 500 Hz PHY prototype (400 baud RRC,
  preamble + unique words, T/2 RLS-DFE, APSK labelled by binary switching, turbo frames of
  OFDM_NARROW's 2592 air bits, normalized to the hardware TX peak). `measure_ack_fer --tx-peak P`
  normalizes every burst to peak P for the matching OFDM baseline.
- Rejected tonight: shrinking the entry fading index toward the Good centre (it hurt the recorded-noise
  channel; BUG-FOLLOW-UPCROSS-FADING-COINFLIP).

**Verification.** GUI gate, old = main 6e6a1331, new = this tree, run side by side (8 KB; Good 3 dB
4 KB):
- ITU Good 5 dB seeds 42/43/45/46: 160 / 230 / 170 / 140 -> **640 / 350 / 420 / 230 bps** (the gate
  fired 6-9 times per run, 0-2 before, all within the first 50 s).
- ITU Good 3 dB seed 42: 40 -> 150 bps; seed 43: 60 -> 40 bps (the run spent 86 % of its time in
  MC-DPSK timeouts across 8 waveform crossings - the open follow oscillation; the same seed went
  927 -> 471 s with the ACK change alone).
- ITU Good 10 dB seed 42: 780 -> 1110 bps (seed 43 with both changes: 490 -> 1130); AWGN 10 dB 1600
  vs 1580 (the gate never fires there).
- ACK table alone (an earlier arm): Good 3 dB 602 -> 428 s and 927 -> 471 s; Good 5 dB 4 seeds
  neutral (timeouts dominated - the gate fix above).
- ctest: 126/126 (`-LE slow`).

---

## 2026-12-02 — StationCore: the GUI and the TNC run one copy of the station (BUG-TNC-STATION-DRIFT)

**What broke.** ultra_gui and ultra_tnc each wired the ProtocolEngine to the ModemEngine themselves
(app.cpp, tools/ultra_tnc.cpp), and the TNC's copy had drifted from the GUI's - the one the gates
measure - in ways no self-pair test could see: besides the PHY_MASK_V1 interleaver (fixed earlier
today) it never disarmed the decoder's chirp-lock PING classification while a CONNECT / CONNECT_ACK
was due (a deeply faded one could be answered with a PONG, the #27 half-open), pushed a private
DQPSK OFDM config to the modem at connect and reset the modem after the disconnect, never restricted
receive to control frames during DISCONNECTING, and deferred tone ACKs by its own rule.

**What changed.**
- `src/gui/modem/station_core.{hpp,cpp}` (new): `ultra::gui::StationCore` holds the GUI's station
  wiring, moved unchanged - the modem -> protocol binding and the tone-ACK staircase, every protocol ->
  modem callback (frames, bursts, PING/PONG, tone ACK with listen-before-ACK, drive advisory, data
  mode, waveform, connect waveform, handshake, teardown, channel-busy, transmitter-keyed), the modem's
  side of every connection change, and `tick()` (deferred-ACK poll, responder PING re-arm). A front end
  supplies `StationFrontend`: its transmitter (`queue_tx`), `tx_active`, `quiesce_input`, `log` and
  display hooks.
- `ProtocolEngine::setStationConnectionChangedCallback`: a second connection-changed slot for the
  station, fired before the front end's from every place that fires it (the TNC bridge owns the
  front end's slot).
- ultra_gui: its callbacks became display hooks; the deferred-ACK state, staircase, teardown flag,
  cached state and responder window moved to the core; the never-enabled pre-encode frame/burst
  carrier-sense deferral (`shouldDeferInQsoDataForTx` was `return false`) is removed.
- ultra_tnc: runs the core; keeps its audio path (OTASim / sound card, half-duplex blanking, PTT),
  TCP host and console. Its private OFDM config, data mode, waveform copies, its own deferred-ACK
  poll, connect-time `setConnectedOFDMMode`, the modem reset after a session and the PING
  SYNC_QUALITY SNR feed are gone; its idle modem state is the GUI's. It now tracks its transmitter's
  key-down (`tx_active`: the MODE_CHANGE retry deadline holds while keyed, BUG-MC-RETRY-SPURIOUS).
- CTest `UltraGuiOtaClient` guards INV-STATION-CORE-001: StationCore registers each owned callback;
  neither front end does.

**Verification.** Old = main 6e6a1331, new = this commit, same gate script, run side by side.
- GUI <-> GUI (`gui_qso_scenario.sh`, 8 KB, AWGN 10 dB, seeds 42/43/44): old 1580 / 1660 / 1590
  bps, new 1580 / 1580 / 1660 bps, all PASS (QPSK R2/3). ITU Good 5 dB 8 KB, seeds 42/43/44: old 210 / 190 / FAIL, new 160 /
  170 / FAIL bps. Seed 44 runs identically to the millisecond on both builds (every crossing at the
  same time), so the core is behaviour-neutral; seed 42's difference traces to one burst descriptor
  the old run recovered by a marginal pinned-bits rescue (fading phase, runs keyed tens of ms apart).
  Seed 44 failing on both is a pre-existing bug (see BUG-FOLLOW-UPCROSS-FADING-COINFLIP).
- TNC <-> TNC, ITU Good -3 dB, connect + one message, seeds 42-46: identical, 5/5 PASS on both
  (connect 37.7-41.7 s, message 14.6-25.4 s); AWGN -8 dB seed 42: identical (connect 37.7 s). Both
  connect on the 16-FSK CONNECT retry after the DBPSK first attempt times out - the old TNC did send
  that retry (the commit message's "never used the 16-FSK connect waveform" is wrong: the connect
  waveform callback only ever carries MC-DPSK; the retry's modulation is chosen in ModemEngine).
- TNC suites (`TncScenario*` x6 incl. Console, `UltraTncSimAudio`): 7/7 PASS, per-message times
  equal to before (Short: connect 17.2 s, 1-900 B deliveries within +-0.2 s).
- GUI -> TNC (`gui_tnc_scenario.py`, AWGN 10 dB, 3 messages + reply): host program PASS, console
  PASS, messages 9 / 12 / 15 s after connect (as after the PHY_MASK_V1 fix).
- CTest `UltraGuiOtaClient` (the INV-STATION-CORE-001 guard), `Protocol`, `TNCSession`,
  `TNCServer`, `TNCConsole` PASS.

---

## 2026-12-02 — ultra_tnc --console: chat and run the TNC from its own terminal

**What was missing.** A TNC operator without a host program had no way to chat: the TNC speaks a
host protocol on a TCP port (commands run on CR, replies end in a bare CR), so a plain terminal client
never ran a command and printed replies over each other.

**What changed.**
- `ultra_tnc --console` (config `console = true`): the terminal is a second command host. Plain text
  is a chat message (`SENDMSG`); `/connect`, `/disconnect`, `/listen on|off`, `/send PATH`,
  `/mycall`, `/status`, `/abort`, `/raw`, `/help`, `/quit` (disconnects first, 30 s limit). Calls,
  messages (`<CALL> text`), delivery receipts, link rate and files print one per line; host chatter
  (OK, IAMALIVE, BUFFER, PTT, SN) does not. It starts with MYCALL and LISTEN ON; logs go to a file
  (`--log-file`, else `<temp>/ultra_tnc_<call>.log`, printed at start).
- `src/tnc/tnc_console.{hpp,cpp}`: the pure translation and formatting (CTest `TNCConsole`).
- `TNCServer`: `postHostLine` (a command line run in the session on the reactor thread, as if the
  TCP host sent it), `setLineObserver` (every line the TNC writes to its host, connected or not),
  `setHostObserver` (a TCP host attaching takes the session; when it leaves, the console's MYCALL /
  LISTEN are re-applied to the fresh session on the reactor thread, so they never land in a later
  host's session).
- `tools/tnc_scenario.py --scenario console` (CTest `TncScenarioConsole`): an operator at BRAVO's
  console answers ALPHA's call, a message each way, `/disconnect`, `/quit` exits 0, no chatter
  printed. `tools/gui_tnc_scenario.py --console`: the same with a GUI caller.

**Verification.** `TNCConsole`, `TNCServer`, `TNCSession` pass; `tnc_scenario.py --scenario console`
(AWGN 10 dB) PASS: connect 17.3 s, ALPHA -> console 4.1 s, console -> ALPHA 8.5 s; `gui_tnc_scenario.py
--console --messages 2` PASS (both messages printed exactly, the typed reply delivered and shown in
the GUI).

---

## 2026-12-02 — GUI and TNC decode each other's OFDM data (BUG-TNC-PHY-MASK-NOT-WIRED); GUI<->TNC harness; TNC chat client

**What broke.** A GUI and a TNC never decoded each other's OFDM data frames: every multi-codeword OFDM
data frame failed at the other end (16 turbo iterations, no convergence, at 6 dB), so each message
waited out two silent OFDM rounds and crossed to MC-DPSK (GUI -> TNC chat at AWGN 10 dB: messages 30-
40 s apart). Root cause: PHY_MASK_V1, negotiated in every current session, switches on the carrier-
LDPC interleaver, which reorders multi-codeword OFDM frames on the air; only the GUI followed it
(app.cpp), ultra_tnc never did.

**What changed.**
- `wireModemToProtocol` (`gui/modem/modem_protocol_binding.hpp`) registers the PHY_MASK_V1 callback
  for every front end; the GUI's own copy is removed. CTest `UltraGuiOtaClient` guards that the binding
  owns it and no front end registers its own.
- `tools/gui_tnc_scenario.py` (new): a scripted `ultra_gui` station calls an `ultra_tnc` station whose
  host only says MYCALL / LISTEN ON, sends chat messages, and the TNC's host answers with SENDMSG;
  checks every `MSG RECEIVED` line exactly, nothing on the data port, `MSG DELIVERED`, and the reply in
  the GUI. `--record` keeps the GUI's audio.
- `tools/tnc_chat.py` (new): a terminal chat client for ultra_tnc (MYCALL, LISTEN ON, messages in and
  out). The TNC executes a command on a carriage return and ignores line feeds, and ends its own
  lines with a bare CR, so plain `nc` never ran a command and printed replies over each other.
- `StreamingDecoder`: a DEBUG line per OFDM turbo decode (session addresses, rate, geometry, iterations).
- Map: the carrier-LDPC interleaver is active on every current session (was "default-off, likely
  removal candidate").

**Verification.** GUI -> TNC, AWGN 10 dB, 3 messages + a reply (`gui_tnc_scenario.py`): before, the
messages arrived 30 / 70 / 78 s after connect and the reply took 34 s, 0 OFDM decodes; after, 9 / 13 /
15 s and 9 s, every OFDM decode OK, no waveform fallback. CTest `UltraGuiOtaClient`, `TncScenario*`
(all five, TNC<->TNC with the interleaver now on at both ends), `UltraTncSimAudio`, `DualListen*`,
`StreamingMCDPSK`, `McDpskDataCombining`, `OfdmCarrierMaskPlumbing` pass. **Wire note:** a TNC with
this fix and an older TNC disagree on OFDM data (run the same build on both); a GUI of any recent
version and a fixed TNC agree.

---

## 2026-12-02 — release: v0.6.4.5-pre-alpha

Release of main (3 commits since v0.6.4.4). Failed MC-DPSK DATA frames combine with their resends
(INV-MCDPSK-DATA-COMBINE-001: matched by content on turbo encoder 2's parity, the end-of-turn flag's
flip pattern applied, every decode judged by the 32-bit session CRC; GUI AWGN -14 dB, 3 messages:
1/3 sessions delivered without it, 3/3 with it; AWGN -15 dB: 0 frames without, 9 recovered by
combining with it), and a lost first frame no longer loses its burst
(BUG-MCDPSK-LOST-FIRST-FRAME-LOSES-BURST). Receive-side only: the wire format is v0.6.4.4's, and a
v0.6.4.4 station can talk to a v0.6.4.5 one (only the v0.6.4.5 side combines). Known limit: below
about -14 dB the tone ACKs, not the data, end the session. CMakeLists VERSION 0.6.4.5; README and
site: latest release, combining.

---

## 2026-12-02 — Failed MC-DPSK DATA frames combine with their resends (INV-MCDPSK-DATA-COMBINE-001); a lost first frame no longer loses its burst

**What broke.**
1. A compact MC-DPSK DATA frame that failed was thrown away: every resend had to decode on its own,
   so a link 1-3 dB under 16-FSK's single-copy threshold delivered almost nothing. That is where real
   stations sit on daytime paths: on air the same day, 80 W into a wire from a Caribbean station read
   -11..-19 dB at 850-2200 km (FT8 reports, web SDR decodes). The OFDM path has combined resends for
   months (`fec::SoftCombineBuffer`, keyed by seq); a compact MC-DPSK frame carries its seq inside the
   one turbo codeword that failed, so it could not be keyed.
2. BUG-MCDPSK-LOST-FIRST-FRAME-LOSES-BURST: a burst whose FIRST frame failed was abandoned, its other
   frames never demodulated (GUI ITU Good -8 dB: a faded first frame cost a 3-frame 16-FSK-F burst and a
   50 s timeout). A failure mid-burst already continued.

**What changed.**
- `McDpskDataCombiner` (`gui/modem/mcdpsk_data_combiner.{hpp,cpp}`), fed by both failure points of the
  compact decode: failed frames are held and matched by CONTENT - sign agreement of t = tanh(LLR/2)
  over turbo encoder 2's parity positions - and combined with later copies (DPSK: LLR sum; 16-FSK: the
  joint tone posterior of `jointMfskSoftBits`, which gained `tone_masks`). The end-of-turn flag is the
  only byte a resend may change; the code is affine, so the two codewords differ by one fixed pattern
  (`turnEndFlipPattern`), applied as flipped LLRs / a tone-index XOR. z only proposes: the 32-bit session
  CRC judges every decode, and the new copy must carry the result.
  - Rejected on measurement: matching on systematic bits or encoder 1's parity (different frames of a
    constant-byte file reached z 12-16: encoder 1 reads the fields in order and the 8-state RSC's
    response is periodic, so two early-field differences look alike), and recognising a decoded frame's
    resend on z alone (no CRC to check it: a different frame could be taken for it on every resend).
  - Found in the GUI A/B and fixed: the fixed-CONNECT pass re-reads a failed frame at the handshake's
    DBPSK profile; that reading replaced the reception's real 16-FSK copy (11-13 copies held at AWGN
    -15 dB, none ever matched). Nothing is stored in that pass, and same-reception replacement stays
    within one rung.
- A lost compact first frame continues its burst at the session rung's fixed positions (primary
  decoder only), when no rung and no v2 decode recover it and its own span carried a frame under 0 dB
  in-band (every MC-DPSK rung decodes from <= -3 dB: a stronger failed frame - an OFDM frame's dual
  chirp - is not a fade of ours). Until a slot decodes the search would resume just past its training
  (BUG-MCDPSK-FAILED-SPAN-SKIP). A lost first frame now reaches the rate controller once, not once per
  pass.
- `ULTRA_MCDPSK_DATA_COMBINE=0` turns the combiner off (A/B); receive-side only, not a wire change.

**Verification.**
- CTest `McDpskDataCombining` (new; PEP-referenced SNR, the real modulator/demodulator/turbo codec): the
  flag's flip pattern is one pattern for every content at every rung; different frames (random and
  constant-byte) stay under kJoinZ while copies of one frame reach kTryZ ~2 dB under threshold; one copy
  decodes from ~-13.5 dB (16-FSK) / ~-0.7 dB (DBPSK): 2 copies 1-1.3 dB under recover 100 % / 96 % of
  failed frames, 4 copies 2.5-2.8 dB under 79 % / 96 % (all-copies oracle 100 %); mixed flags combine
  with the resend's flag; a reception never combines with itself. `StreamingMCDPSK` (`compact burst,
  first frame lost`: first frame 40 dB down under channel noise, frames 2-3 decoded, one loss report;
  every DISCONNECT-at-the-listener case still decodes). `MfskJointCombining` unchanged.
- GUI A/B, same binary, combining off / on, 3 messages per run, AWGN -14 dB, seeds 21-23: off 1/3 PASS
  (475 s FAIL, 392 s PASS, 406 s FAIL), on 3/3 PASS (247, 318, 429 s; 4 frames recovered by combining).
  File transfers at AWGN -12/-13 dB and ITU Good -8 dB (6 pairs): combining never engaged (every lost
  frame's resend decoded alone); AWGN even, Good -8 two pairs slower with combining on, traced to a
  chirp at correlation 0.19 missed in one run's noise realization (the runs diverged before any combiner
  activity).

## 2026-12-02 — release: v0.6.4.4-pre-alpha

Release of main (10 commits since v0.6.4.3), driven by the first on-air tests (40m and 20m from a
Caribbean station, received on public web SDRs). Weak links: the MC-DPSK chirp at the burst peak and
joint combining of 16-FSK handshake retries (lab PING floor -13 -> -17 dB, CONNECT -11 -> -16 dB with
six copies), no PONG for a failed CONNECT, CFO steps followed and +-100 Hz acquisition. Real noise: a
receive impulse blanker and per-symbol noise (80m QRN 0 dB 269 -> 168 s; 16-FSK R1/4 at -14 dB QRN 3/30
-> 30/30 frames), one in-band SNR convention, OFDM entry floors re-measured on the peak-limited TX
(GUI, final build against 72337aab, 9 pairs at 0-5 dB: 1461 -> 1260 s total, -14 %; the -20.6 % in the
entry below was measured before the follow kept its floors). Also: VOX-keyed radios, a lone DATA frame at the lowest
rate on its pilot grid, TNC `SENDMSG`/`SENDFILE`, no 16 s GUI startup freeze without a recording
device. **Wire change:** not compatible with v0.6.4.3 (36-byte CONNECT; lone frames coded below the
session rate). CMakeLists VERSION 0.6.4.4; README and site: latest release, OFDM entry thresholds
in peak SNR, blanker / VOX / CFO / combined-handshake highlights, first one-way on-air test.

---

## 2026-12-02 — OFDM entry floors re-measured on the peak-limited TX; noise-effective MC-DPSK SNR; per-symbol up-step margin test

**What broke.**
1. The OFDM entry floors (AWGN 2.5, Good 5 dB under `ULTRA_FAST`) were measured on 2026-11-12 on the gate's
   old average-level TX model. Since 2026-11-21 the gate runs the peak-limited model (every burst at the same
   PEAK, as a real radio), on which MC-DPSK loses more than OFDM; the floors were never re-measured. Forced
   OFDM against forced MC-DPSK (GUI gate, 2 KB, three seeds, 54 runs, all PASS) put the crossover at dial
   ~2.5-3 dB on AWGN (total time OFDM/MC-DPSK: 1 dB 676/583 s, 3 dB 292/315, 5 dB 180/247, 7 dB 149/189)
   and at or below 0 dB on ITU Good (0 dB 1382/1574 s, 2 dB 1224/2178, 4 dB 421/593, 6 dB 362/335,
   8 dB 247/272), while the floors held links on MC-DPSK up to dial ~5 dB (AWGN) and ~5.5 dB (Good).
2. With the per-symbol noise (2026-12-01), the 16-FSK reading became the ratio of the means: accurate, but
   under atmospheric crashes it understates what a decoder that knows each symbol's noise extracts (the
   quiet between crashes carries data). Publishing that capacity-equivalent value as the reading was tried
   the same night and withdrawn: the reading decides OFDM entry and the up-crossing, OFDM's decoder knows
   no per-symbol noise, and the credit sent a 40m power-line 0 dB session into OFDM (304 s against 177 s).
3. The up-step margin test re-decoded the frame with synthetic noise scaled on the ~60 ms inter-chirp gap,
   the noise between crashes: under QRN it under-added and stepped up on frames with no margin.

**What changed.**
- `kOFDMEntryFloorAwgnMeasuredDb` 2.5 -> 0.5, `kOFDMEntryFloorGoodMeasuredDb` 5 -> 2.0 (`waveform_selection.hpp`,
  derivation in the comments): on this TX the DBPSK CONNECT reads ~dial - 5.45 dB (AWGN) / the selection
  ~dial - 3.5 dB (Good, fading basis included) and the OFDM judgment adds the 2.9 dB PAPR correction, so
  OFDM is entered from dial ~3 dB (AWGN) and ~2.5 dB (Good), each slightly above its measured crossover
  (a failed crossing costs more than a late one).
- `NoiseLevelProfile::effectiveSnr` (INV-MCDPSK-NOISE-BINS-001 (c)): the capacity-equivalent SNR
  2^(mean_k log2(1 + gamma m / s^_k)) - 1 over the shrunk per-symbol noise - the ratio of the means on
  steady noise and fading, above it under crashes (unit test: +1.8 dB at 10x crashes 1/8 of the time,
  derivation +2.2). A diagnostic (the DPSK noise-bin log line); the 16-FSK reading stays the ratio of the
  means, the quantity OFDM decisions need.
- The waveform follow keeps its own floors (`ofdmFollowFloorShiftDb`, `kOFDMFollowFloorAwgnDb` 2.5 /
  `kOFDMFollowFloorGoodDb` 5, the previous values, passed to `selectLadderRungPaprCorrected` as a floor
  shift in `Connection::sessionLadderPick`): its judgment runs on the session's DPSK DATA-scale readings,
  ~2.9 dB above the CONNECT's control scale the entry floors were re-measured on. Judged against the new
  floors it crossed at dial ~0 dB (GUI: 40m power line 0 dB 304 s against 177 s, AWGN 2 dB 214 against
  135 s, both from a crossing that failed); moved onto the control scale with them it stopped crossing at
  AWGN 3 dB (212 s against 104). One scale for both is BUG-FOLLOW-ENTRY-TWO-SCALES.
- `mcDpskUpperRungMarginTest`: (f-1) x the noise the frame carried, symbol by symbol
  (`MultiCarrierDPSKDemodulator::lastNoiseLevels` / `lastNoiseVariancePerSample`, `preambleSamples`); the gap
  snapshot only when the frame has no profile.
- Tried and reverted the same night (KNOWN_BUGS): the OFDM LTS fading noise term 1/(2 gamma_c M) (Rician
  low-SNR moments and the demodulator's DD/LLR gates on that index - Good 5 dB 539 s against 153 s), and a
  one-call connect-pool feed (BUG-CONNECT-POOL-DOUBLE-INSERT: it doubles every pool consumer's horizon).

**Verification.** CTest `ConnectionPolicy` (the PAPR-correction test now places OFDM under the ACTIVE
floor), `WaveformPolicy`, `McDpskNoiseBins` (effective SNR checks), full suite. GUI A/B against main
(72337aab), same seeds, floors alone (env override on the candidate): AWGN 4 dB 137/119 -> 97/95 s,
5 dB 82/76 -> 58/52 s, ITU Good 2 dB 565 -> 179 s, 4 dB 182 -> 159 s; AWGN 3 dB and Good 1 dB even.
Whole night against main, 32 pairs (follow on the entry floors, before the follow floors): AWGN, ITU
Good / Moderate / Poor -20.6 % total time (AWGN 5 dB 75/74 -> 55/60 s, Good 2 dB 485/459 -> 133/338 s,
Good 8 dB seed 83 168 -> 85 s; AWGN 0/20 dB and Moderate 20 dB identical), recorded beds +20 % from
premature follow crossings (40m power line 0 dB 177 -> 304 s) - fixed by the follow floors, then re-run:
power line 0 dB 150 -> 141 s (no crossing), QRN 0 dB 176 -> 118 s, AWGN 2 / 3 / 5 dB 182 / 180 / 74 ->
150 / 110 / 58 s, Good 2 dB 316 -> 229 s. Every run PASS.

## 2026-12-01 — Per-symbol noise as the decoder sees it (INV-MCDPSK-NOISE-BINS-001); one in-band convention (INV-INBAND-001)

**What broke (BUG-SNR-BLIND-TO-CRASHES).** Atmospheric noise is crashes of tens of ms over a quieter
floor, under the blanker's threshold. Every MC-DPSK noise estimate saw the floor BETWEEN crashes: the
DPSK fading index subtracted the median decided-step residual, so the crashes' power swings read as
fading (0.26-0.44 at 0 / -4 dB on an 80m QRN bed: the Good class), and the connect pick added its fading
basis (+6.6 dB) and entered OFDM at a true 0 dB (GUI: sel -3.0 -> 8.0, one frame resent 8+ times).
The DPSK LLRs had one scale per frame (full confidence inside a crash); 16-FSK's noise was a frame-wide
median (its reading sat near -10 dB whatever the QRN SNR). Separately, three in-band conventions
coexisted: FIR-measured powers (the simulator's dial), a nominal "2900 Hz" in the MC-DPSK data-aided,
16-FSK and margin-test conversions, and OFDM per-carrier; the reference FIR's noise bandwidth is
2606.1 Hz, so the 2900 estimators read 0.46 dB low, and the DPSK data-aided carried a flat "+0.5 dB
residual calibration" that was that gap (its measured error table was flat across SNR).

**What changed.**
- `MultiCarrierDPSKDemodulator`: every DPSK symbol is also correlated at nc + 1 Hann-windowed noise
  frequencies between the carriers (m = floor(spacing/2) symbol-rate bins off each, orthogonal to the
  nearer carrier, >= 2 bins from the other); 16-FSK takes the median of its non-maximal tones over the
  exact order-statistic mean. One `NoiseLevelProfile` (the noise's mean, its own swing separated from
  the estimation spread, per-symbol levels shrunk by empirical Bayes) gives: the temporal fading index
  less what the noise explains, mean AND swing; per-symbol LLRs (DPSK frame scale x sqrt(w_k); 16-FSK
  log-I0 metrics and EM at each symbol's noise; the joint handshake combiner carries the per-symbol
  noise); the 16-FSK reading on the frame's mean noise (ratio of the means); a DPSK noise-referenced
  SNR (logged, not routed yet). Steady noise keeps the former LLRs (shrinkage factor ~0).
- `inBandNoiseBandwidthHz()` (include/ultra/dsp.hpp): the reference FIR's sum h^2 x fs/2, computed from
  the filter; used by the data-aided (its +0.5 dB removed), 16-FSK and noise-bin SNRs, the up-step
  margin test's synthetic noise (it added 0.46 dB less than its margin) and the burst-tail chi-square
  tests. `kMfskOverDbpskReadingDb` 6.0 -> 6.5: its measured 5.7-6.5 dB compared a 16-FSK reading on
  the 2900 convention with a DBPSK one already on the FIR's; on one convention the spread is 6.2-7.0
  (published 16-FSK readings move < 0.05 dB).

**Verification.** CTest `McDpskNoiseBins` (new): modem bandwidth = simulator's; the noise-bin SNR reads
the FIR-referenced truth to 0.1 dB at 0-20 dB on three geometries; a steady channel under crashes reads
no fading while a real 0.3 Hz fade reads its depth; a crash's LLRs <= 0.5x the clean ones.
`MCDPSKSnrCalibration`: data-aided table unchanged (+0.4/-0.1/-0.1/0.0/+0.4/+0.1 dB). `MfskJointCombining`:
one copy = single-frame bits; floors unchanged on Gaussian noise. Full CTest 135/135.
`tools/lowsnr_floor` (decodes; old -> new; same seeds):

| Frame | Noise | SNR | old | new |
|---|---|---|---|---|
| DBPSK CONNECT | 80m QRN | -10 dB | 4/48 | 18-20/48 |
| DBPSK CONNECT | 40m power line | -9 dB | 30/48 | 39/48 |
| 16-FSK handshake | 80m QRN | -14 / -12 dB | 3 / 21 of 40 | 13 / 28 of 40 |
| 16-FSK R1/4 session | 80m QRN | -14 dB | 3/30 | 30/30 |
| all | AWGN, ITU Good, Moderate, quiet 20m | cliff | - | within +-2/48 |

GUI (fading-index part, same binary, noise bins off -> on): QRN 0 dB now MC-DPSK (was OFDM), QRN 3 dB
180 -> 156 s, power line 0 dB 178 -> 139 s; AWGN 0, Good 5/15, Moderate 20 identical picks and
throughput. On the GUI the CONNECT's noise-bin SNR read within ~1 dB of the truth on AWGN, Moderate,
QRN and power line, where the routed data-aided reading read 2.4-4 dB high on the three real-noise beds.

## 2026-12-01 — Receive impulse blanker (INV-RX-BLANKER-001); gate on recorded noise (`--noise-bed-wav`); no dial readout

**What broke.** Real HF noise is impulsive: 20m from a Caribbean station (FT-891, AGC off, 5 min) has
kurtosis 3.24 and 4000x the Gaussian rate of samples beyond 6 sigma. Every LLR in the modem assumes
Gaussian noise, so a crash makes confident wrong bits, and the simulator's noise was Gaussian only
(BUG-SIM-NO-IMPULSIVE-NOISE).

**What changed.**
- `tools/gui_qso_scenario.sh --noise-bed-wav FILE` (with `--channel real_hf_loop`): OTASim adds a
  recorded noise bed at the run's SNR (48 kHz 16-bit mono loop; beds from web SDRs: an 80m
  atmospheric QRN night, a 40m power-line buzz, a quiet 20m day).
- `dsp/impulse_blanker.hpp`, run by `ModemEngine::feedAudio` before both decoders and carrier sense:
  a sample over Z x a slow |x| envelope (tau 85 ms) is zeroed with an 8-sample guard (0.4/B for a
  2.4 kHz IF filter). Z = 7.30 solves erfc(Z/sqrt(pi)) = one false blank per hour on Gaussian audio;
  the envelope clips each block's magnitudes at 3x itself so a burst does not raise it; a block
  whose median is over 2x the envelope - or the rest of a block after a hit - is a station keying
  up and re-seeds the envelope. Nothing absolute (INV-RX-LEVEL-001). `ULTRA_RX_BLANKER=0` = off.
- The GUI's SNR meter shows the receiver's in-band SNR only: the "dial" readout
  (`evidenceBoundedDialEquivalentSnrDb`) is gone. It converted a fading reading to a dial value
  through the connect pick's basis, which no operator can check against anything.

**Verification.** CTest `ImpulseBlanker` (new): Gaussian 120 s never blanked; 2 ms bursts blanked
with no collateral beyond the guard; a +40 dB keying station and a +9 dB mid-block onset never
blanked (the onset test fails without the look-ahead: 156 samples); tone and clipped OFDM never
blanked. GUI gate, 1-6 KB, `--cfo-hz 7.3`, blanker off -> on (same build):

| Noise | SNR | off | on |
|---|---|---|---|
| 80m QRN | 20 dB | 2660 bps | 2880 bps (2.5/B guard) |
| 80m QRN | 8 dB | 1030 bps | 1080 bps |
| 80m QRN | 0 dB | 269 s | 168 s |
| 40m power line | 8 dB | 1200 bps | 1170 bps |
| 40m power line | 0 dB | 140 s | 139 s |
| 20m quiet | 0 dB | 153 s | 153 s |
| AWGN | 20 / 8 / 0 dB | 2900 / 1160 / 152 s | 2890 / 1240 / 152 s |
| ITU Good | 15 / 5 dB | 1200 / 134 s | 1200 / 132 s |
| ITU Moderate | 20 dB | 1270 bps | 1270 bps |

The first guard (2.5/B, 50 samples) blanked 15 % of the power-line bed and doubled its 0 dB time
(140 -> 288 s); 1/B (20) still cost 14 % at 8 dB; 0.4/B is neutral there and best on QRN.

## 2026-12-01 — CFO: follow a link whose frequency moved (INV-CFO-007); OTASim `--cfo-step`; ptx/prx MC-DPSK session rungs

**What broke (found on air).** 40m and 20m tests from a Caribbean station (FT-891, 80 W) recorded
on web SDRs: at Bonaire (950 km) 40m decoded every frame up to OFDM QPSK R3/4, the first Ultra data
over a real ionosphere ("16FSK data test", 16-FSK, 16-FSK-F, DQPSK, OFDM QPSK R1/4). On 20m the same
receiver decoded 14 CONNECTs and no data. Measured against the exact transmitted 16-FSK waveform
(matched search over CFO x time, interferers notched), the link's CFO was +73 Hz for the first three
blocks and -18 Hz after: the web SDR corrected its clock (5.2 ppm -> our FT-891's -1.3 ppm) between
100 and 144 s. Every later chirp read -13.7 +- 0.2 Hz at correlation ~0.5 and the decoder logged
`CFO sanity: measured=-13.7, known=73.2, corr=0.51, diff=-86.8 > 1.0, using known`: the drift clamp
(`limitConnectedCFODrift`) replaces any reading more than 1 Hz from an established CFO when the
chirp's correlation is under kChirpTrustCorr (0.85) or the receiver is connected, and only 0.85
chirps vote in the session median. On air chirps lock at 0.36-0.6, so the first CFO was final
(BUG-CFO-STEP-NEVER-FOLLOWED). An idle receiver did the same to a frame from another station.

**What changed (INV-CFO-007).** A dual-chirp reading is within the multipath phantom bound of the
truth (`signal_policy::chirpMultipathPhantomBoundHz`, the 2 ms design delay spread x sweep rate / 2:
4.8 Hz wideband, 0.5 Hz narrowband OFDM; moved from `streaming_decoder.cpp`) or a false peak. The
clamp still holds phantoms (inside the bound) exactly as before. Beyond it:
- an idle receiver takes the reading (`CFOTracker::seedFromChirp`, unconnected arm);
- a connected receiver holds it one reading; the next reading beyond the bound that agrees within
  2 x the bound proves a CFO step: it becomes the measurement and the session reference, the
  certificate and older readings are dropped (`confirmStepLocked` / `adoptStepLocked`; the same rule
  in `seedFromChirpConnectedAnchor` for the OFDM full anchor);
- a connected MC-DPSK compact first frame that fails at the held CFO is re-demodulated at its own
  chirp's reading at every rung; a CRC pass adopts the step at once (`decodeMcDpskCompactFirstFrame`
  -> `CFOTracker::adoptDecodedStep`).
The decoder passes the active waveform's chirp bound (`StreamingDecoder::chirpPhantomBoundHz`).

**Sender side (tone ACKs).** A connected OFDM sender keeps its tracker across turnarounds and an ACK
carries no chirp: after the step its ACK search stayed on the old value (`cfo_prior=-7.30
cfo_halfwidth=4.8`), two armed windows expired, the transfer stalled ~40 s (it recovered only
because 25 ms tones leak 27 Hz; 200 ms tones would not). Now a CRC-proven ACK decoded beyond the
tracked value's phantom bound re-centres the next ACK searches on its offset (+- one hypothesis step)
until the tracker catches up, and an armed window that expired undetected widens the next search to
the whole acquisition range (`StreamingDecoder::tone_ack_offset_hz_`,
`ToneBurstAckMonitor::consecutiveExpiredWindows`). The ACK's offset never enters the tracker (half
a Goertzel bin: +-10 Hz at 25 ms).

**Acquisition range +-100 Hz (INV-CFO-008, BUG-CFO-ACQUISITION-50HZ).** The PING's chirp signature,
the tone ACK's no-prior search and the MC-DPSK training clamp stopped at 50 Hz while the chirp
accepts 100 Hz: GUI AWGN 0 dB at +73 Hz, BRAVO logged `PING check PATH2 ... chirp_cfo=73.00 Hz
(max=50 Hz)` for every PING and never answered. One constant now (`sync/cfo_acquisition.hpp`):
+-100 Hz wideband (a TCXO rig against an un-compensated one, ~5-7 ppm at 14 MHz), +-50 Hz for a
narrowband chirp (500 Hz IF filter; BUG-FALSE-NARROWBAND-LOCK's wideband-fragment pairs read 58.9 Hz),
chosen from the active chirp (`StreamingDecoder::cfoAcquisitionRangeHz`,
`cfoAcquisitionRangeHzForChirp`). The tone ACK's 75 Hz tone spacing is inside the wider search: a
whole-tone hypothesis is resolved by the Costas pattern and the CRC (`test_acquisition_range_offsets`:
+-90 Hz decoded at 25 and 100 ms). False ACKs: `ack_noise_h0` at +-100 Hz, 0 CRC-passing noise
decodes at z >= 1.9 (the wide search's floor is 2.2) in 20.8 armed hours at 25 ms and 9.4 at 100 ms
(as at +-50: 0); the CRC-passing rate at low z did not grow (0.22 % vs 0.24 % of windows).

**Simulator (fidelity).** `gui_qso_scenario.sh --cfo-profile T:HZ,...` (and the shortcut
`--cfo-step T:HZ`) -> `ota_simulator serve --lobby-cfo-profile ... --lobby-rx-cfo-profile-scale
BRAVO:1,ALPHA:-1`: the dial offset follows a piecewise-linear profile over channel time (a step: a
retune, a clarifier, a receiver's clock correction; a ramp: a rig warming up), phase-continuous and
chunk-invariant (`FrequencyShiftChannelModel`, `ChannelConfig::cfo_profile`).

**Tools.** `ultra ptx MSG -w mcdpsk -m 16fsk|16fsk-f|dqpsk` sends a compact session DATA frame at
that rung (`joinMcDpskSessionRung`); `ultra prx -s SENDER -d RECEIVER` adds a receiver per MC-DPSK
session rung, labels a frame with the rung it decoded at (`makeMcDpskCompactResult` now sets
`decoded_mcdpsk`/`decoded_mcdpsk_mod`, which compact frames never did; the protocol's
`noteRxFrameMcDpsk` reads them, with no effect today since control frames set them before any reply),
does not report an undecoded session frame's chirp as a PING, and merges one frame heard by two
receivers. CTest `CliLoopback` gains 16-FSK, 16-FSK-F and DQPSK cases.

**Verification.**
- CTest `StreamingSignalPolicy` 173/173 (`test_cfo_step`: step on two agreeing readings, two
  disagreeing false peaks prove nothing, phantoms still clamped, idle takes it, OFDM anchor step,
  decode-proven step); `ChannelCoreModels` (`checkCfoStep`: frequency before/after > 120 dB apart,
  no click, chunk-invariant, a 0 -> 20 Hz ramp at +10.4 Hz half-way, profile parsing); `CliLoopback`.
- Recordings: the full 20m Bonaire recording now decodes 19 CONNECTs (was 14), 16-FSK 2/2,
  16-FSK-F 2/2, OFDM QPSK R1/4 1 (was no data); 40m unchanged.
- GUI gate, main vs this change (same seeds and channel; final build with the ACK side and the
  +-100 Hz range):
  - AWGN 0 dB MC-DPSK 2 KB, +73 Hz stepping to -18 Hz at 150 s (mid-transfer): main FAIL (never
    answered a PING at 73 Hz), this change PASS 394 s (BRAVO held one reading, then took the step;
    ALPHA re-centred its ACK search 7 times);
  - AWGN 15 dB OFDM 8 KB, +7.3 -> -20 Hz at 40 s: main 491 s / 140 bps (8 ACK windows expired), this
    change 113 s / 750 bps;
  - ITU Good 15 dB OFDM 8 KB, +7.3 -> -30 Hz at 40 s: main FAIL (0 B in 390 s), this change PASS
    97 s / 910 bps;
  - static +90 Hz: AWGN 15 dB OFDM 2040 / 2050 bps (main's high-SNR PING path still answers); AWGN
    0 dB MC-DPSK at -90 Hz: main FAIL, this change PASS 153 s;
  - no step: AWGN 20 dB 2890 / 2890, ITU Good 15 dB at -23.5 Hz 1580 / 1570, Moderate 20 dB 1270 /
    1270, Good 5 dB 230 / 240, AWGN 0 dB at 0 Hz 70 / 70 bps (main / this change);
  - drift (`--cfo-profile`): AWGN 12 dB OFDM 16 KB +4.5 Hz in 2 min (inside the phantom bound) 2010 /
    1910 bps; AWGN 2 dB MC-DPSK 2 KB +4.5 Hz in 3 min 285 s (8 ACK windows expired) / 259 s (1);
    AWGN 12 dB OFDM 16 KB +30 Hz in 3 min 720 / 1180 bps; ITU Good 12 dB OFDM 12 KB +30 Hz in 3 min
    main FAIL (0 B in 727 s, 66 clamps), this change PASS 293 s / 370 bps (9 steps).

## 2026-12-01 — Weak-link handshake: chirp at the burst peak (+6 dB PING/PONG), joint 16-FSK copy combining, no PONG for a failed CONNECT

**Found on air.** The first real-HF test (a Caribbean station, FT-891 50-80 W, inverted V, 20m daytime,
`~/ultra_onair/onair_run.sh`: CAT-keyed test sequences recorded on six public web SDRs at 950-3960 km,
decoded with `ultra prx`) heard Ultra's sync chirps at four receivers and at a friend's ultra_tnc
~6000 km away, but never a frame. A CW measurement on the same receivers put the station at -12..-16
dB in 3 kHz (11-24 dB under the band's kilowatt stations, as 50 W into a wire predicts).

**What was broken.**
- **The MC-DPSK chirp rode 4-6 dB under the burst's peak** (BUG-MCDPSK-CHIRP-UNDER-PEAK). On a
  peak-limited transmitter the training symbols (every carrier in phase, peak 1.0) set a PING's peak
  while its chirp is generated at 0.5: chirp 6.0 dB under the peak in a PING/PONG, 3.7-4.0 dB in a
  DBPSK CONNECT. Lab PING floor: -12 dB PEP-SNR.
- **Bit-identical 16-FSK handshake retries were decoded one at a time** (BUG-HANDSHAKE-RETRIES-NOT-
  COMBINED): up to nine CONNECT retries per attempt, each alone (floor -11 dB).
- **A failed CONNECT was answered with a PONG** (BUG-PONG-ON-FAILED-CONNECT): the PING verdict calls a
  chirp with nothing decodable after it a PING. The GUI's guard (20 s after its PONG) does not cover a
  20-30 s retry interval, and the TNC never set it.

**What changed.**
- `ModemEngine::liftMcDpskChirpToBurstPeak` (INV-MCDPSK-CHIRP-PEAK-001): after the TX filter and the
  clip, the chirp of every MC-DPSK burst goes to the peak of the rest of the burst and the burst back
  to 0.8. The encoder records the chirp's span (`StreamingEncoder::takeMcDpskChirpSpan`, reset at
  every encode entry). Fitting before the filter was tried and is wrong: the filter smooths a DPSK
  payload's peaks, the chirp ended above them and the payload lost 2.2 dB.
- Joint 16-FSK demodulation of failed handshake copies (INV-HANDSHAKE-COMBINE-001):
  - `MultiCarrierDPSKDemodulator::jointMfskSoftBits` shares the sent-tone posterior across copies and
    re-estimates each copy's amplitude from it (one copy gives `demodulateMfskSoft`'s bits exactly).
    Summing per-copy bit LLRs, tried first, lost ~2 dB at four copies.
  - `StreamingDecoder::combineHandshakeMfskCopies`: up to 8 copies within 150 s, all of them then each
    leave-one-out; a later copy whose tones match a decoded frame's beyond 5 sigma of chance is that
    frame again (the responder replays its CONNECT_ACK).
  - `handshake_mfsk::signature` / `signatureZ`: the 29 tones every handshake frame sends, learned at
    start by encoding random frames. z >= 3 keeps a failed copy for combining; z >= 6 makes a failed
    frame "not a PING" (no PONG). Noise reads 0.01 +- 0.98 (max 4.8 in 2000 spans).
  - `handshake_mfsk::wireBytes` is the M-FSK frame transformation, now shared by the encoder and the
    signature.
- `ultra ptx connect-fsk` emits the 16-FSK CONNECT retry (the on-air and lab tests use it).
- `tools/gui_qso_scenario.sh` runs both stations with their own empty `HOME`
  (BUG-GATE-READS-OPERATOR-SETTINGS: the operator's `tx_drive` 0.25 made every run 6 dB weaker than
  its `--snr-db`).
- None of this is a wire change: transmit levels and receive-side decoding only; older stations
  decode the new frames and the new receiver decodes older ones.
- Independent review before merge found, and this change fixes:
  - retry recognition compared all 162 tones, so a call-back or a new caller's CONNECT (49-78
    shared tones through common fields) would have been taken for the old frame: it now compares the
    81 parity tones only (different frames 2-7, chance 5);
  - a combined decode now stands only if the new copy carries the decoded codeword, and the copies
    and reference are dropped at session end;
  - positions use a monotonic sample clock (`reset()` restarts `total_fed_` after every
    transmission), not the wall clock;
  - the chirp span is read from the waveform that generated the preamble (the narrowband control
    chirp is 2200 ms, not 1200: half of it would have stayed 6 dB down);
  - `postProcessTx` returns the lead-in instead of leaving it in a member another thread could
    overwrite.
  The -15 dB gate then found two older defects in the M-FSK handshake attempt
  (BUG-MFSK-HANDSHAKE-ATTEMPT-STALE-SPAN): a waveform in a 16-FSK session did not keep the frame's
  samples (the attempt re-read a stale frame), and the attempt demodulated the whole session-length
  span. A half-open responder therefore never recognized a CONNECT retry; fixed in
  `MCDPSKWaveform` (samples kept for every frame; `mfskSoftBitsOfLastFrame(tones, data_symbols)`
  reads only the handshake frame's span).
  The receiver also measures the chirp's POWER (the physical-SNR ring behind the entry cap and the
  SNR sanity test, and the idle SNR's reference), calibrated on the pre-lift chirp. Read lifted, the
  ring went from 15.1 +- 2.1 to 19.3 +- 4.1 dB at AWGN 20 and the ITU Good 6 dB entry picked
  8-codeword frames; the sync now takes the lift back off, measured as the chirp's excess over the
  unlifted training beyond the pre-lift ratio N/4 (ring 14.0 +- 1.5 dB; DBPSK and 16-FSK frames read
  2.0-2.9 dB conservative, PINGs exact). BUG-PHYSICAL-SNR-RING-MIXED-SCALES logs the convention mix
  this exposed.
  Under the simulator's non-default average-level TX model (`--tx-model sim`) the louder chirp lowers
  the rest of a DBPSK burst by ~1 dB: compare A/Bs across this change on `hardware` only.

**Verified.**
- Lab (`ultra prx`, noise in 3 kHz referenced to the 0.8 transmit peak, 16 Hz dial offset, 6 seeds):
  PING 1/6 at -13 dB before, 6/6 at -17 and 5/6 at -18 after. 16-FSK CONNECT through the decoder:
  1 copy -11 dB; 4 copies 4/4 at -15; 6 copies 3/3 at -16. A 16 Hz offset costs nothing (an earlier
  "2 dB" was the test script's: a frequency shift overshoots the peak; noise is now referenced to the
  transmit peak).
- `MfskJointCombining` (new): 1 / 2 / 4 / 8 copies decode at -11 / -13 / -15 / -16 dB.
  `TxBurstHardwareNormalization` proof 8 (new; fails at -6.0 / -3.7 dB with the lift disabled).
  ctest 133/133.
- GUI gate, hermetic, AWGN -13 dB, 16 Hz, seed 1, one message: main FAIL (276 s: every CONNECT failed,
  five PONGs for failed CONNECTs); this change PASS in 134-140 s (CONNECT decoded from 2 copies, the
  CONNECT_ACK replayed on the recognized duplicate and decoded from 2 copies, message exact). At -15 dB
  both stations connect (CONNECT from 4 copies, ACK from 3); the 16-FSK R1/4 data then fails, the
  data rung's floor (~-12 dB), as expected.
- No regression (hermetic GUI gate, main vs this change, same seeds): AWGN 20 dB 10 KB 2900 / 2890 bps;
  ITU Good 15 dB 1560 / 1530 and 1210 / 1200; AWGN 3 dB 2 KB 210 / 220; Good -5 dB message PASS both.
  ITU Good 9 dB 4 KB, six fresh seeds: 4150 / 4100 bps total (2 lower, 2 higher, 2 equal); Good 6/9 dB
  runs vary up to 2x between repeats of the SAME binary and seed (two large gaps traced to a lost
  DBPSK CONNECT_ACK and to a tone-ACK staircase taking a fade-trough reading), so single pairs there
  decide nothing.
- On air: re-decoding the 16:26 UTC 20m recording (80 W, twelve 16-FSK CONNECTs) at Bonaire (950 km),
  the CONNECT decodes from 3 combined copies and three later copies are recognized as it:
  the first Ultra frame decoded over a real ionosphere. Bermuda and Vermont kept 9 signed copies each
  but did not decode (~-17 dB).

---

## 2026-11-30 — TNC: SENDMSG and SENDFILE (whole messages, named files, delivery receipts)

**Missing:** the TNC moved only a byte stream on its data port. A client got no message boundaries
(two quick messages could arrive as one chunk), no file names, no delivery receipt per message, and
nothing told it a file had finished. A GUI chat message to a TNC came out of its data port as raw
bytes; a GUI file arrived as raw bytes too.

**Changed (ProjectUltra extensions, `docs/TNC_INTERFACE.md`):**
- `SENDMSG <text>` -> `MSG QUEUED <id>`, later `MSG DELIVERED <id>` / `MSG FAILED <id>`; the peer
  gets `MSG RECEIVED <from> <text>`. It uses the GUI's message path (`ProtocolEngine::sendMessage`).
- `SENDFILE <path>` -> `FILE QUEUED <bytes> <name>`, later `FILE SENT` / `FILE FAILED <name>`; the
  peer saves the file under its own name in `--receive-dir` (default `~/Downloads`) and reports
  `FILE RECEIVED <bytes> <path>`. It uses the GUI's file path (`ProtocolEngine::sendFile`).
- A received text message reaches the host as `MSG RECEIVED` and no longer also comes out of the data
  port. Data-port traffic (binary objects) is unchanged.
- How it is wired:
  - The engine's message-status event now says whether it is a binary block or a text message
    (`MessageTxStatusEvent::binary`).
  - The TNC's engine adapter splits the outcomes: a data-port block or staged unit that fails keeps
    the old send-failed path, while text messages and named files are reported on their own.
  - File completions are matched in the order the files were handed over.
  - The receiver tells a named file from a data-port unit by name: the TNC stages its own units as
    `ultra_tnc_tx_<call>_...`.
  - Notices reach the command port as a new server event (`TNCEventType::Notice`).

**Verified:**
- `TncScenarioExtensions` (new, `tools/tnc_scenario.py --scenario extensions`), AWGN 10 dB, two real
  `ultra_tnc` over OTASim, PASS:
  - SENDMSG received in 4.0 s and confirmed at 5.1 s, the reply in 7.5 s.
  - No stray copy came out of either data port.
  - An 8000-byte file named `photo test.bin` arrived byte for byte in 42 s, with `FILE SENT` at 43 s.
  - The data port still carried 300 B and 200 B afterwards.
- `TNCSession` unit cases for the commands.
- ctest 132/132.
- Not yet tested against the GUI (its chat to a TNC, a TNC file to the GUI).

---

## 2026-11-30 — VOX-keyed radios: answers wait out the peer's VOX delay; a trigger fill keeps frames whole (INV-TX-RELEASE-001)

**Broken (BUG-VOX-REPLY-IN-HANG):** a radio keyed by VOX stays in transmit for its VOX delay after the
audio stops and hears nothing meanwhile. Every answer here starts ~150 ms after the peer's audio
(the TX lead-in), so it landed inside that delay. The simulator could not show it: every station keyed
instantly and released ~70 ms after its audio. New OTASim VOX model (`--vox ATTACK_MS:HANG_MS`, both
gate scripts), ITU Good 20 dB, 21 KB GUI file, PTT 2690 bps: VOX 200 ms 2110 bps, VOX 500 ms FAIL
(BRAVO decoded every burst; each 408 ms tone ACK fell inside ALPHA's 500 ms hang). TNC pingpong, VOX
500 ms: FAIL on AWGN 10 and Good 15.

A second VOX effect: the VOX keys on the audio itself, so the first tens of ms of each transmission
never reach the air. A light-preamble frame (0.21 s, turn tokens) lost its sync to that: with the wait
alone, turn changes took 16-32 s instead of ~7.

**Changed:**
- **Wire:** CONNECT / CONNECT_ACK carry the sender's transmit release (`tx_release_10ms`, payload
  16 -> 17 B, frame 36 B in the same 2 R1/4 codewords): VOX delay + 30 ms T/R, 0 for PTT
  (`connection_policy::ownTxReleaseMs`).
- **Wait:** `ModemEngine::postProcessTx`, the path of every transmission, grows the silent lead-in to
  cover what is left of the peer's release since its audio ended (`peerTxReleaseRemainingMs`: the
  channel's last busy instant on OFDM, else the last decode).
- **Trigger fill:** a station whose own radio keys by VOX fills its OFDM lead-in after the 30 ms relay
  floor with the existing settling symbols (`voxTriggerFill`), so the VOX keys on them, not the frame.
- **Settings:** GUI "VOX delay (ms)" (shown for rig "None (VOX/external)" or Hamlib VOX) and
  `ultra_gui --vox-delay-ms`; `ultra_tnc --vox-delay-ms`.
- **Simulator:** OTASim `--lobby-vox-attack-ms/--lobby-vox-hang-ms` (both TX paths; a burst shorter
  than the attack still keys the radio); the scripts pass the delay to the stations unless
  `--vox-unannounced` (the pre-fix arm). Test `SessionHalfDuplexBlackout` (`checkVox`,
  `checkVoxShortBurst`); `FrameV2` round-trips the release byte.

**Wire change:** not compatible with v0.6.4.3 (CONNECT is 36 bytes).

**Verified (1 seed per cell, attack 30 ms):**

| | PTT | VOX 200 ms before / after | VOX 500 ms before / after | VOX 1 s after |
|---|---|---|---|---|
| GUI file, Good 20 dB, 21 KB | 2690 bps | 2110 / 2380 bps | FAIL / 2160 bps | 2020 bps |
| TNC pingpong, AWGN 10 dB | 101 s | | FAIL / 136 s | |
| TNC pingpong, Good 15 dB | 111 s | | FAIL / 124 s | |

The gap to PTT is the waiting itself: a VOX radio really is deaf for its delay after every
transmission. ctest 131/131. PTT unchanged on the final build: GUI file Good 20 2480 bps (the same seed
gave 2490 and 2690 on the previous build: real-time run-to-run spread), TNC pingpong AWGN 10 101 s.

---

## 2026-11-30 — A lone DATA frame rides the lowest rate on the session's pilot grid (INV-LONE-RATE-001)

**Broken (BUG-SHORT-FRAME-FADE-LOSS):** a short message is one DATA frame at the session's rung, the
bulk's QPSK R2/3 or R3/4. 41 bytes in 8 codewords that hold 486 at R3/4. On ITU Good 15 dB it was lost
on a fade in 5 of 40 turns, and each loss cost the ~8.7 s ARQ timeout plus a resend.

**Changed:** a wideband compact DATA frame sent on its own (`encodeFrame`/`encodeFrameLight`, not a
burst member) is coded at the lowest rate on the session's pilot grid that holds its payload
(`ofdm_link_adaptation::sameGridLowerRates`, `StreamingEncoder::encodeStandaloneFrameBytes`). Coherent
modulations: R1/2 under R2/3 and R3/4 (all sp8); 32QAM/64QAM R3/4 (sp5) -> R1/4. Same carriers, symbols and
length, so the same airtime. No descriptor carries a lone frame's rate, so a receiver whose session-rate
decode of a non-burst frame fails (and whose LTS shows a frame, chi >= ln 1000) decodes the same soft
bits at each of those rates, lowest first; the CRC picks. Burst members are unchanged.

**Wire change:** a receiver without the retry (v0.6.4.3 and earlier) cannot decode a lone frame
coded below the session rate.

**Verified:**
- `OfdmCompactFrame` (`testLoneFrameRate`): 40 B at a QPSK R3/4 session is coded R1/2, a payload too big
  for R1/2 rides R2/3, one too big for R2/3 stays R3/4. A receiver set to R3/4 decodes all three.
- With AWGN at 4.5 dB in-band, the R1/2 lone frame decodes 6/6 and the R3/4 frame 0/6 (measured: R1/2
  from 4 dB, R3/4 from 6). The test fails with the TX rule off and with the RX retry off.
- ctest 130/130.
- TNC `bulk_then_short`, ITU Good 15 dB, the same 20 seeds as the light-token build (20/20 PASS both):

| | light tokens (main) | + lone rate |
|---|---|---|
| Reply after bulk, median / mean / max | 9.0 / 10.7 / 24.9 s | 9.0 / 8.7 / 9.2 s |
| Forward message, median / mean / max | 7.7 / 9.2 / 24.5 s | 7.8 / 8.3 / 19.4 s |
| Turns over 15 s | 5 of 40 | 1 of 40 |
| Session mean | 89.8 s | 87.2 s |
| 6000 B bulk, median / mean | 35.8 / 39.8 s | 36.8 / 39.0 s |

  33 lone frames were coded below the session rate, all decoded. The one slow turn (seed 94218) was
  already at QPSK R1/2, which has no lower rate on its grid; its frame met a fade at EVM 5.3 dB.
- GUI file gate (21 KB): Good 20 seeds 42/43 2490/2490 bps, AWGN 10 seed 44 1850 bps, all PASS,
  identical to the light-token build.

---

## 2026-11-30 — GUI no longer freezes 16 s at startup without a recording device; Hamlib telemetry open no longer floods

**Broken (BUG-GUI-AUDIO-OPEN-NO-ENDPOINT-STALL):** on a Windows PC with no active recording endpoint
(USB radio interface unplugged, headset off), `ultra_gui` showed a blank window for ~8 s, drew once,
froze another ~8 s, and came up OFFLINE ("manual audio init required"). Root cause, measured with SDL
2.32.10 called directly: `SDL_OpenAudioDevice(NULL, capture)` blocks **8.001 s** in the WASAPI backend
before failing "Element not found", while opening a present device takes 0.020 s and
`SDL_GetNumAudioDevices(1)` already returned 0 at no cost. `startRadioRx()` makes that call from the
render loop, which also drains RX audio and ticks the protocol (INV-GUI-LOOP-001); startup stage 2
paid it twice. The same blocking open was reachable from Connect / Start RX, the settings callbacks,
the no-data rearm and the TX output open.

**Changed:**
- `src/gui/audio_device_policy.hpp` (new): `gateAudioDeviceOpen(requested, live_count)` refuses an
  OS-default open when SDL counts zero endpoints in that direction; a named device or an unknown
  count (-1) is always attempted (SDL resolves names against its own list and fails at once).
- `AudioEngine::openInput/openOutput` apply the gate before touching SDL;
  `liveDeviceCount()` and `lastInputOpenNoEndpoint()` expose the result. Covers every GUI call site
  and `ultra_tnc`.
- `App`: an RX start that fails for lack of an endpoint sets `radio_rx_waiting_for_device_`; startup
  stage 2 stops its 3 s retry loop; `pollRxDeviceArrival()` checks SDL's live count once a second and
  starts RX when a recording device is connected (device lists refreshed). The OFFLINE line shows
  "no recording device" with a tooltip.

**Exposed and fixed (BUG-HAMLIB-TELEMETRY-OPEN-FLOOD):** once startup stopped stalling, every launch
logged `PTT: Hamlib rig command queue is full` ~6 times. The GUI calls `startTelemetry()` every frame
until the rig is open, and each call queued an `Open`: ~8 requests during the ~130 ms first `rig_open`
against a 4-deep queue. On a rig that cannot open, those queued Opens also bypassed the worker's
5-60 s backoff, so `rig_open` was retried back-to-back. `HamlibRigDriver::startTelemetry()` now
returns at once when the worker is running (the worker's poll path owns reopening with backoff), the
same contract `CatPttDriver::startTelemetry()` already had.

**Verification:**
- Windows 11, no recording endpoint, `build/Release/ultra_gui.exe`: before, RX start attempts at
  8.280 s and 16.284 s, both failed; after, `no recording device present` at 0.290 s, window
  responsive at 0.44 s, no queue-full errors.
- CTest `AudioDevicePolicy` (new): gate truth table; AudioEngine on SDL's dummy driver (default
  opens, an absent named device fails in < 1 s and is not reported as "no endpoint").
- CTest `HamlibRigDriver`: new case calls `startTelemetry()` 100× during the first open; fails
  without the fix ("command queue is full"), passes with it.
- Full `ctest --test-dir build -C Release` on Windows/MSVC: 126/127 pass; `ChestNmseProvenance` is
  Not Run (BAD_COMMAND: a bare `.sh` registered as the test command, which Windows cannot execute;
  pre-existing, unrelated).

---

## 2026-11-30 — release: v0.6.4.3-pre-alpha

Release of main (47 commits since v0.6.4.2). The Windows zip ships `libz.dll` again: from 0.6.3 to
0.6.4.2, `ultra_gui.exe` and `ultra_tnc.exe` did not start on a clean Windows (GitHub #39, entry
below). Also: short messages after a bulk go interactive, light turn tokens and a TURN_REQUEST retry
priced by its waveform (Good 15, 20 seeds: reply median 11.7 -> 9.0 s, forward 13.2 -> 7.7 s), and
the 2026-11-29 cleanup (96 dead experiment switches, ~8,500 lines). No intended wire change, but
mixed 0.6.4.2/0.6.4.3 sessions are not tested: run the same version on both stations.
CMakeLists VERSION 0.6.4.3; README and site latest-release lines.

---

## 2026-11-30 — Windows bundle ships zlib (GitHub #39)

**Broken:** since 0.6.3 the Windows `projectultra-windows.zip` had no zlib DLL. `ultra_gui.exe` and
`ultra_tnc.exe` both import `libz.dll` (gRPC links zlib). On a clean Windows they exit at start with
STATUS_DLL_NOT_FOUND (0xC0000135); `ultra.exe` does not import it and runs. Root cause: the CI vcpkg moved
to zlib 1.4, whose DLL is `libz.dll` (CI log: `Found ZLIB: .../x64-windows-release/lib/libz.lib`). The
bundle list in `packaging/package_operator_bundle.sh` named `z.dll` and skipped a missing file silently.

**Changed:** the list now has `libz.dll`, `z.dll` and `zlib1.dll`. New `packaging/check_windows_imports.py`
reads the PE import table (normal and delay-load) of every bundled .exe/.dll. It fails the package when an
import is neither in the bundle nor part of Windows (API sets, or System32 minus the VC++ redistributables,
which the runner has and a fresh Windows does not). A renamed dependency now fails CI instead of shipping.

**Verified:** run on the released 0.6.4.2 zip, the checker reports exactly `MISSING libz.dll` for
`ultra_gui.exe` and `ultra_tnc.exe`. CI_RESULT

---

## 2026-11-30 — Light turn tokens; TURN_REQUEST retries priced by their waveform

**Broken.** After the bulk-routing and TURNOVER-hold fixes (entry below) a direction change still
cost ~4 s for the TURN_REQUEST -> TURNOVER round trip, two thirds of it two 1.2 s chirp anchors
(each full-anchored 20-byte token 1.41 s on the air, 0.21 s with the light preamble). A light
variant was measured on the rig in 2026-08 (handover 4/4 vs 1/4) and never adopted. And a lost
TURN_REQUEST waited for the ARQ's whole-window timeout before its retry (BUG-TURN-REQUEST-RETRY-WINDOW-RTO,
44.8 s at window 16: 61.6 s for a 30-byte reply).

**Changed.**
- `Connection::setLightControlOnceCallback` -> `ModemEngine::transmitNextLight`: a TURNOVER answering a
  decoded TURN_REQUEST (its peer decoded our frames moments ago and is listening for the answer) and a
  first-try TURN_REQUEST ride the light preamble on wideband OFDM. Retries, the B2F first-turn
  TURNOVER (our first OFDM frame after the MC-DPSK handshake), narrowband and MC-DPSK keep the full
  anchor.
- `turnRequestRetransmitMs`: the ARQ one-frame timeout joins the bound only where it is per-frame-count
  (MC-DPSK's table) or off wideband OFDM.
- `sendTurnRequestIfNeeded`: after a request on the robust waveform, the retry waits
  `robustControlRoundTripMs` (~22 s for 16-FSK-F), the round trip its MC-DPSK answer rides. Without
  it the shorter interval keyed a retry over every TURNOVER (seed 10293: FAIL, 43 tokens keyed).
- `tools/tnc_scenario.py`: `idle_turns`, replies after 20, 60 and 180 s of silence.

**Verified.** ctest 130/130 (new `test_turn_request_retry_intervals`, fails with the robust pricing
off). TNC `bulk_then_short`, ITU Good 15 dB, the same 20 seeds, 20/20 PASS:

| build | reply 40 B median / mean | forward 30 B median / mean | session mean |
|---|---|---|---|
| main 852fb3be | 11.7 / 11.6 s | 13.2 / 13.7 s | 99.0 s |
| ecae389a (entry below) | 10.2 / 11.8 s | 10.3 / 10.7 s | 92.3 s |
| this change | 9.0 / 10.7 s | 7.7 / 9.2 s | 89.8 s |

76 of 79 light turn tokens arrived; the three lost (all first-try requests) were retried on MC-DPSK and the turn
changed in ~24 s each. Remaining outliers (19-25 s) are lost DATA frames (BUG-SHORT-FRAME-FADE-LOSS).
`idle_turns` (light-token build, AWGN 10 / Good 10 / Good 15): every token after 20, 60 and 180 s of
silence decoded first try; a reply after an idle gap takes 5.2-7.2 s.
All 14 TNC scenarios pass on AWGN 10 (seed 42) and Good 10 (seed 43). pingpong 98 / 115 s (main 124 / 166),
marathon 823 / 1387 s (main 1013 / 1528). One slower run: Good 10 reconnect 116 s (main 84). Its second PING
was lost (24 s PING timeout, the handshake does not use light tokens), and its one reply DATA frame faded
(BUG-SHORT-FRAME-FADE-LOSS). The turn change itself took 2.7 s.

## 2026-11-30 — Short messages: interactive after a bulk; no control-frame hold after TURNOVER

**Broken.** A 30-40 byte TNC message took 11-13 s at ITU Good 15 dB (TNC `bulk_then_short`, 20 random
seeds on main 852fb3be: reply median 11.7 s, forward 13.2 s). Two of the costs were not physics:
1. `TNCSession` locked a connection onto the burst (file) transport once any bulk had bursted
   (`bulk_burst_started_`, cleared only at connect), so every short message after a bulk went as a
   file transfer: 2 frames, 4.1 s keyed for 30 bytes, instead of one 2.6 s frame. The lock exists to
   keep a body's tail behind its bursted prefix; that only matters while the prefix is unacknowledged.
2. `Connection::handleTurnover` held `dataTurnControlGuardMs()` (one full-anchored control frame,
   ~1.4 s wideband) before the first DATA of the new turn. The decoded TURNOVER is the peer's last
   transmission (its repeat was deleted with ULTRA_TURNOVER_REPEAT); only its TX tail remains, and
   our TX lead-in covers its T/R recovery. No reason for the hold was recorded (it arrived in a May
   ladder commit).

**Changed.** `src/tnc/tnc_session.cpp` `flushDataTxBuffer`: the burst lock ends when the modem
backlog is 0 (every burst byte acknowledged). `src/protocol/connection_handlers.cpp` `handleTurnover`:
the guard is `kDefaultTxTailMs`.

**Verified.** ctest 130/130. TNC `bulk_then_short`, ITU Good 15 dB, 7.3 Hz, hardware TX, the same 20
random seeds (`scratchpad tnc_good15_seeds.txt`), sequential:

| build | pass | bulk 6000 B median | reply 40 B median / mean | forward 30 B median / mean | session mean |
|---|---|---|---|---|---|
| main 852fb3be | 20/20 | 40.4 s | 11.7 / 11.6 s | 13.2 / 13.7 s | 99.0 s |
| routing fix only | 20/20 | 35.2 s | 11.6 / 13.0 s | 11.7 / 15.4 s | 97.6 s |
| both (this change) | 20/20 | 36.0 s | 10.2 / 11.8 s | 10.3 / 10.7 s | 92.3 s |

The bulk is faster too: its sub-4096-byte tail now goes interactive once the first 4096-byte burst is
acknowledged. The first DATA of a turn is lost about 1 time in 10 in every build (4/40 with the hold
cut, 5/40 with it; main 0/20 on the one direction it sends interactively): a single QPSK R2/3 frame
fading at 15 dB, each loss an ~8.7 s timeout (BUG-SHORT-FRAME-FADE-LOSS). All 13 TNC scenarios (`--scenario all`), one seed each, branch vs main, both
13/13 PASS on both channels:

| AWGN 10 dB (seed 42) | main | this change |
|---|---|---|
| pingpong B-turns (4 short replies) | 10.1-10.5 s | 8.7-8.8 s |
| pingpong A-turns (90-300 B) | 11.4-13.1 s | 9.7-12.3 s |
| bulk_then_short: bulk / reply / forward | 36.2 / 11.3 / 13.2 s | 32.5 / 9.8 / 10.2 s |
| marathon (5 sessions) | 1013 s | 924 s |

| ITU Good 10 dB (seed 43) | main | this change |
|---|---|---|
| pingpong whole scenario | 166 s | 116 s |
| bulk_then_short: bulk / reply / forward | 52.0 / 36.0 / 18.4 s | 51.8 / 9.1 / 9.1 s |
| chunked 400 B | 36.6 s | 27.7 s |
| marathon (5 sessions) | 1528 s | 1321 s |

Single fading seeds carry ~30 s fade-loss timeouts in both builds (main: pingpong turn 6 35 s; this
change: short b2a 5 B 41 s), so the Good column is a locator; the 20-seed table above is the measure.

## 2026-11-29 — Docs: historical write-ups archived; docs/README is an index

- **What was wrong:** `docs/` held 119 Markdown files, about 72 of them dated investigation
  notes, handoffs and session logs, with the living documents mixed in. `docs/README.md` was last
  updated 2026-05-07, and two live references already pointed at missing files
  (`docs/REFACTOR_PROGRESS.md` in AI_COLLABORATION.md, `docs/AGENT_TASK_BACKLOG.md` in a
  recordings README).
- **What changed:** 54 historical docs moved to `docs/archive/` with `git mv` (names and contents
  unchanged). A file stayed in `docs/` if CLAUDE.md, README.md, a living doc or a source/test
  comment cites it. 25 living and 37 reference docs remain. All references to a moved file in
  non-archived Markdown now read `docs/archive/<name>`. No source file cited a moved doc.
  `docs/README.md` is now an index (living docs by topic, reference docs with what each measured
  or decided, a pointer to the archive); `docs/archive/README.md` lists every archived file in one
  line.
- **Verification:** a script checked every `docs/...md` path and relative `.md` link in the tracked
  Markdown and source files. Outside `docs/archive/` none is broken. Archived files still cite their
  neighbours at the old `docs/<name>` paths; their contents are left as they were.

## 2026-11-29 — Cleanup: 96 dead experiment switches frozen, ~8,500 lines removed (branch `cleanup-night`)

- **What was wrong:** a year of A/B experiments left 174 `ULTRA_*` environment switches in src/.
  Most had a decided default but kept the losing arm, its state and its tests: code paths no
  production run takes and nobody tests in combination. Many comments described the wrong default
  (ARQ_MOVE_EPOCH, CONNECT_SNR_POOL, WIRE_SNR_FRESH, RETX_TROUGH_PACING, PRESERVE_ANCHOR_WAIT,
  DESC_ARMED_ACCUM, LLR_REJECT_SHAPE, QAM16_CW16 and both ladder knobs read "default OFF" but ran
  ON; CRATER_REANCHOR_HOLD read ON but ran OFF; COHERENT_PAPR_DB said 9 dB but was 0;
  CONNECT_SNR_FADE_BASIS said 2.0 but was 5.0).
- **What changed:** 96 switches are frozen at what the code did with the variable unset and the
  other arm deleted (174 -> 78; full list in MODEM_INFRASTRUCTURE_MAP.md §6). Larger removals:
  provisional-key HARQ (`HARQ_PROVISIONAL`), the delay-domain pilot interpolator, LTS DFT denoise
  and CFO averaging (`tools/lts_estimate_mse.cpp` with them), ACE PAPR, the short-anchor
  descriptor, partial-SACK descriptor repair, the long-LDPC 8PSK/QPSK R3/4 frames, MC-DPSK ACK
  repair and measured RTO, SACK salvage, keepalive ACKs, commanded geometry, the silent ACK
  repeat. Also deleted: the unused `AdaptiveModeController` (REMOVAL_BACKLOG R9). Test suites that
  pinned knobs to their off arm (test_connection_adaptive, test_connection_policy) now run the
  production arm.
- **Kept:** operator/test forces, the `ULTRA_FAST` stack and the knobs waiting on a hardware A/B
  (R14-R19), `ULTRA_PEAK_CONTROL`, `ULTRA_SIM_PAPR_PENALTY`, `ULTRA_MAX_BURST_AIRTIME_MS`, all
  diagnostic/oracle knobs.
- **Second pass (orphans):** provisional-key HARQ leftovers (`decodeFixedFrame`'s
  `harq_key_provisional`, `SoftCombineBuffer::ProvisionalContext`, the always-zero profiler counters),
  `CfoTracker::rollbackToCertified`, the silent-ACK-repeat policy helpers,
  `selectBurstLiftingZ`/`physicalDataFrameCodewordsFor` (always 27 / the logical CW count), the SR-ARQ
  sacked-frame-discarded callback, `countUnackedFrameIdentities`, `mcDpskFirstFrameLookaheadMs`, the
  latent controller's tie-break probe.
- **Third pass (unreachable paths):** with every sender on LDPC Z=27, the receive-side Z=81
  machinery (classic long-geometry recovery, commanded-geometry resolver, learned rung-geometry table,
  the decoder's Z test override, `measure_ack_fer --ldpc-z`) is gone; with cross-frame interleave
  frozen off, the interleaved-burst TX/RX paths, `fec::BurstInterleaver`, the descriptor interleave
  flag and `measure_ack_fer --burst-interleave` are gone. `kUnifiedSeqEnabled`/
  `kInteractiveToneAckEnabled` (frozen true) inlined. Renames: `setBurstGroupSize`,
  `groupStartMarkerLatched`. Air bytes unchanged: BURST_HEADER byte 5 is still written as 27 and now
  ignored on receive; bit 0 of byte 4 (was the interleave flag) is reserved, always 0.
- **Comments:** ~700 dated history comments in src/, include/ and tests/ rewritten to say what the
  code does now and why (src/ dated comment lines 508 -> 0); a strip-comments checker confirmed no
  code changed. Fixed comments that contradicted the code (MC-DPSK rungs, `kFadingGoodMax` 0.76,
  OFDM_NARROW window 4, ALC drive ceiling 0.70, AWGN entry floor 2.5 dB, among others).
- **Structure:** `connection.cpp` (9,100 lines) split by topic into connection.cpp,
  connection_session.cpp, connection_data.cpp, connection_rate.cpp, connection_arq.cpp,
  connection_follow.cpp (+ connection_internal.hpp); the MC-DPSK decode moved out of
  streaming_ofdm_decode.cpp into streaming_mcdpsk_decode.cpp. Pure moves (line-multiset check).
- **Leftovers:** the burst-group callback's always-false `interleaved` argument; misleading
  interleave names on the live burst-group padding (`shouldPadBurstGroup`, `kBurstGroupFrames`,
  `isBurstGroupedOFDMMode`); four unread Connection members; `use_burst_transport_` (always true)
  inlined; tests/bench_fade_interleave.cpp; the last compiler warnings in src/ and tools/.
- **Docs:** 54 historical write-ups moved to docs/archive/; docs/README.md is an index.
- **Verification:** ctest 130/130 (tests deleted with the code they covered); CI green on Linux,
  macOS, Windows. GUI gate main vs branch, 4 cells x 3 seeds (AWGN 20 / Good 20 / AWGN 3 / Good -2,
  7.3 Hz): AWGN and Good 20 identical to the second, AWGN 3 within 1-7 s. Good -2 dB (1 KB) varies
  with timing: the same channel seed lands on one of a few outcome patterns (230 / 276 / 316 s on
  seed 33 on both builds); a DSP-only build that cannot change MC-DPSK logic shifted the mix as
  well.
- **OPEN before merging to main (AWGN 3 dB, 4 KB):** builds that contain commit dbad9617 (cross-frame
  interleave paths deleted) show occasional slow runs: 7 of 25 took 186-246 s, against 0 of 35 runs on
  main and on the earlier cleanup commits (worst 182 s). Means over seeds 44-99: main 160 s, after the
  knob freezes 157, after the orphan pass 158, after the Z=81 removal 158, final 171. The slow runs lose
  one group's descriptor (header CRC mismatch after a robust retry), the search re-anchors, and the rate
  verdict for that group arrives ~14 s late as "geometry-unproven-hold". Not root-caused: the reviewed
  hunks of dbad9617 read as equivalent, and the post-split build 72cbf5e6 (which contains it) ran 6/6
  clean. AWGN 20, ITU Good 20 and ITU Good -2 dB are equal to main.
- **Follow-up 2026-11-29 morning: the slow run is not caused by dbad9617.** A build of this branch with
  dbad9617 and dc45635c reverted (`cleanup-revert-interleave`, 12 seeds 44-166) produced the same slow
  run once: seed 155 took 245 s with the same descriptor CRC failure, extra backstops and
  "geometry-unproven-hold". The branch tip on six new seeds (111-166) ran 6/6 clean, 146-157 s. Totals:
  8 slow runs in 78, 7 of them in builds containing dbad9617 (7/31 vs 1/47); the mechanism is
  pre-existing, and the remaining rate gap is treated as run-to-run timing variance at 3 dB. Tracked as
  BUG-DESC-LOSS-UNPROVEN-HOLD in docs/KNOWN_BUGS.md.

## 2026-11-28 — README: one current performance table

- The README carried a per-release performance history (v0.5.2.1 through v0.6.4.2, on two
  different SNR scales). Replaced with one table of the latest release's goodput (peak SNR scale),
  plus the raw PHY rates with the 64QAM rungs added; per-release detail lives in the release notes.
  Website note updated to match; unverified "64QAM" mode labels dropped from the 25-30 dB rows.

## 2026-11-28 — fix(gui): 8PSK constellation and channel-class label; `--screenshot` for docs images

- 8PSK constellation was a solid ring on fading channels while frames decoded: the display
  projected every coherent 8PSK point onto the unit circle (kept from the differential D8PSK
  display that the A3 refactor removed), so faded carriers' noise weighed as much as clean ones.
  It now plots the equalized point like QPSK/QAM (display only; LLRs untouched). GUI ITU Good
  20 dB: eight clusters instead of a ring; AWGN 20 dB 16QAM unchanged.
- "[acquiring]" next to the live rung was the Doppler-coherence channel-class label (needs 60-90 s
  of OFDM to become confident); beside a decoding rung it read as "sync not acquired". It is now
  hidden until confident.
- `ultra_gui --screenshot PREFIX --screenshot-at T1,T2` saves the window (read back from the
  renderer, so it works with the display asleep) and `gui_qso_scenario.sh --screenshots T1,T2`
  passes it to both stations. Used for the website/README image.
- Verified: GUI Good 20 dB 21 KB PASS 2490 bps with the screenshots; AWGN 20 PASS 3890 bps.

## 2026-11-28 — docs: project website (GitHub Pages) and stale README facts

- New `site/` (one static page: what it is, modes, measured performance, tester call, getting
  started; sitemap + robots) published by `.github/workflows/pages.yml` to
  https://secup.github.io/ProjectUltra/ on every main push touching `site/`. Search engines ranked
  a third-party mirror carrying a May README above the GitHub repo.
- README: "How it works" said OFDM from 6 dB / 8 dB on Good (the floors are 2.5 / 5 dB since
  2026-11-12) and listed MC-DPSK as DBPSK/DQPSK/D8PSK (16-FSK / 16-FSK-F / DQPSK) and OFDM without
  64QAM; the roadmap still said "validate v0.6.2". Corrected; website link added.

## 2026-11-28 — fix(diagnostics): Windows reports go to %LOCALAPPDATA%\ProjectUltra\diagnostics

- What broke: `defaultDiagnosticsDir()` only looked at `HOME`, which Windows does not set, so
  report bundles and session debriefs went to `diagnostics\` relative to the working directory
  (wherever the app was launched from, possibly an unwritable Program Files folder).
- Change: on Windows, `%LOCALAPPDATA%` (then `%APPDATA%`) + `ProjectUltra\diagnostics`;
  `ULTRA_DIAGNOSTICS_DIR` still overrides. macOS/Linux unchanged.
- Verified: builds; Windows path compiles in the CI matrix.

## 2026-11-28 — fix(gui): the diagnostics consent prompt states the real RX audio window

- What broke: the consent dialog told the operator the app keeps "the last two minutes" of RX
  audio; the diagnostics ring has kept 10 minutes (`AudioRing::kDefaultWindowSeconds` = 600) since
  the pre-alpha window was widened. An operator consenting to two minutes was recording ten.
- Change: the text prints `kDefaultWindowSeconds / 60`, so it follows the constant.
- Verified: ultra_gui builds; text-only change.

## 2026-11-28 — release: v0.6.4.2-pre-alpha

Release of main at e56f5b85 (42 commits since v0.6.4.1). NOT over-the-air compatible with 0.6.4.1:
`BINARY_OBJECT` {0x05, id} (TNC binary blocks), the transfer identity in FILE_DATA / FILE_START /
FILE_BLOCK, and `OBJECT_RESUME` {0x06, ...} are wire changes (entries of 2026-11-23 later and
2026-11-26 below). CMakeLists VERSION 0.6.4.2; README latest release + v0.6.4.2 tables.
Verified (v0.6.4.1 vs v0.6.4.2, same current gate script for both, 1 seed): GUI file AWGN 20 74/75 s,
Good 20 99/99, Good 8 186/124, Good 5 317/306, AWGN 3 437/350, Good -2 291/221, AWGN -5 247/246;
TNC pingpong AWGN 0 / AWGN 6 / Good 3 stalled on v0.6.4.1, 417 / 168 / 409 s on v0.6.4.2, Good 8
224/197, Moderate 15 207/187. ctest 134/134.

## 2026-11-27 — fix(protocol): an MC-DPSK first TURN_REQUEST goes one rung down when that answers sooner (R9)

**Broken (BUG-MCDPSK-TURN-REQUEST-AT-DATA-RUNG):** in an MC-DPSK session every first TURN_REQUEST rode the
session rung, which the receiver raises on turbo data frames; the request is one LDPC codeword ~1 dB
weaker. TNC pingpong on d1605389, 12 runs: first requests at MC-DPSK DQPSK answered 1 of 8 (AWGN 0 dB:
0 of 6), at 16-FSK-F 71 of 71; each loss cost the 18 s retry (R8 then stepped the rung down, and the
next data turn's tone ACKs raised it again).

**Changed:** `planControlTx` TurnRequest (link_control_plan.hpp): R7's expected-time rule
(`turnRequestRobustIsFaster`) inside an MC-DPSK session, between the session rung and the rung below
(`robust_once` at `mcDpskRungBelow`). `Connection::noteTurnoverForRequest` credits the outstanding
attempt in an MC-DPSK session (every reply arrives on MC-DPSK); R8's step-down retry counts as the
robust attempt, so its round trip prices the rule. The request log names the rule and rung.

**Verified:** ctest 134/134 (LinkControlPlan `rule9_...`). TNC pingpong vs d1605389, seeds 61-63: AWGN 0
1246 -> 1253 s (one DQPSK loss per station remains: the rule needs a measured robust round trip), Good 3
1357 -> 1269, Good 8 623 -> 566, AWGN 3 910 -> 866; total 4136 -> 3954 s, 12/12 PASS both. R9 fired 8
times; no request it sent was lost.

## 2026-11-27 — fix(tx): a wideband OFDM frame sent alone gets its rung's peak control

**Broken (BUG-OFDM-SINGLE-FRAME-LINEAR-TX):** peak control (default on since 2026-11-21) ran only on bursts
(`transmitBurst` -> `applyPeakControl`). Every OFDM frame sent through `ModemEngine::transmit()` - a
one-frame data round and every OFDM control frame (TURN_REQUEST, TURNOVER, MODE_CHANGE, DISCONNECT, ACK)
- stayed linear; `transmit()` clipped MC-DPSK only. On a peak-limited transmitter each burst is scaled
to the same peak, so these frames rode ~6 dB (crest 8.3 -> 2.6 dB at QPSK R1/4) below the bursts around
them. TNC pingpong AWGN 6 dB: ALPHA read BRAVO's singletons at LTS signal ~350 / in-band 0 dB against
730-820 / 4-6 dB for ALPHA's bursts in the other direction, and lost 9 of 11; the session flapped
between OFDM and MC-DPSK all run, and a 9-byte message waited 87 s. The same gap is the likely cause
of BUG-TURN-REQUEST-OFDM-AT-FLOOR's "OFDM control frames arrive at 0-3 dB".

**Changed:** `ModemEngine::applyOfdmPeakControl(samples, mod, rate)` (the OFDM half of `applyPeakControl`,
headroom from the rung's EVM threshold); `transmit()` applies it to every OFDM_CHIRP frame at the
rung the encoder sent it at (`StreamingEncoder::lastFrameModulation/CodeRate`: the data mode, or the
hardened control profile for a control frame - h = 0 at QPSK R1/4, as a burst of that rung). The
EVM rate selector only observes burst groups, so no reading changes its scale.

**Verified:** ctest 134/134. TNC pingpong vs 6f3ac57d (10 cases): 3416 -> 2076 s, all PASS (AWGN 6 seeds
61/62 362/347 -> 149/133 s, Good 5 448/417 -> 260/248, Poor 12 528/542 -> 499/249, Moderate 15
250/202 -> 128/159, AWGN 10 194 -> 124, Moderate 20 126 -> 127). GUI file gate, paired, 22/22 PASS:
AWGN 20 3890 bps and Good 20 2490 bps both arms; Good 8 seeds 61-63 130/226/138 -> 117/247/158 s;
AWGN 3 308/336/388 -> 316/282/333; Moderate 15 74 -> 65; Good 5 438/240 -> 317/215; total 2452 ->
2224 s.

**Rejected alongside:** a backlog-bounded follow patience (a sender whose backlog fits one MC-DPSK
burst crosses down after tau(n) instead of the 60 s ski-rental cap). Before this fix it gained 7 % on
the same 10 TNC cases (3616 -> 3374 s, mixed per case); on top of it, 2076 -> 2380 s (Poor 12 seed 62
249 -> 508). The 60 s waits it targeted were the unclipped singletons; patch kept in the session
scratchpad, not shipped.

## 2026-11-27 — fix(protocol): an unanswered MC-DPSK TURN_REQUEST steps the rung down (link-control rule R8)

**Broken (BUG-MCDPSK-TURN-REQUEST-STUCK-ON-RUNG):** TNC pingpong, AWGN 0 dB, peak-limited TX, base 420185c4:
6 of 6 runs (and the data-stage build, 6 of 6) failed at turn 4. ALPHA re-sent its TURN_REQUEST every
18 s at the session's DQPSK R1/4 for 240 s; BRAVO measured each at -7 dB (data-aided) and every
decode failed. A single LDPC control codeword sits ~1 dB above the turbo data frame of the same rung,
so the rung that carried the previous 180 B turn could not carry the request, and nothing ever changed
the request's rung: R3 (retry into silence rides MC-DPSK) covers OFDM sessions only.

**Changed:** `planControlTx` TurnRequestRetry (link_control_plan.hpp): in an MC-DPSK session a retry into a
peer silent for a whole retry interval (R3's evidence) sets `step_down_to` = `mcDpskRungBelow(session_mod)`;
`Connection::sendTurnRequestIfNeeded` applies it before the frame is encoded, as the DISCONNECT retry does
for R5. The receiver already re-demodulates a failed first frame at every rung, and its tone ACKs step
the session back up with the 6 dB margin test. CTest LinkControlPlan `rule8_...`.

**Verified:** ctest 134/134. TNC pingpong seeds 61-63 (base 420185c4 / data stage / data stage + R8): AWGN 0
0/3 / 0/3 / 3/3 PASS (415-416 s; R8 fired twice per run, turn 4 delivered in 53 s); Good 3 1/3 / 3/3 /
3/3 (1375 s); Good 8 3/3 all (1068 / 875 / 1029 s); AWGN 3 3/3 all (1138 / 1229 / 1149 s); total 7/12,
9/12, 12/12. GUI file gate AWGN -5 dB seeds 61-62: 419 / 420 s (base 422 / 422).

## 2026-11-27 — fix(rx): a compact MC-DPSK first frame decodes at the end of its own span

**Broken (BUG-MCDPSK-FIRST-FRAME-LOOKAHEAD-LATENCY, closed in KNOWN_BUGS the same day: no DBPSK-configured decoder seen in the A/B logs):** after the control stage failed, a connected
compact MC-DPSK receiver waited for the longest first frame the peer may send (4 codewords at DBPSK,
340992 samples) before decoding a data frame at any rung; a 16-FSK-F 3-codeword frame (259072) waited
1.7 s past its end, a DQPSK one longer.

**Changed:** `StreamingDecoder::mcDpskFirstFrameStages` (streaming_ofdm_decode.cpp) generalizes the
control stage: the stages are one control frame and one compact data frame at the configured rung
(`getMinSamplesForCWCount(1)`, `getMinSamplesForCompactFrame`), each kept only below the full span
(`mcDpskFullFirstFrameSamples`). `decodeCurrentFrame` at a staged slice tries the frame header, then
`decodeMcDpskCompactFirstFrame`; on failure `mc_stage_index_` advances for that sync. Nothing changes
when the decoder is configured at DBPSK (its data stage is the full span) or a 16-FSK look-ahead is
pending.

**Verified:** ctest 134/134; TNC log "MC-DPSK compact first frame decoded from a 259072-sample span". TNC
pingpong vs 420185c4, seeds 61-63: Good 3 1/3 -> 3/3 PASS, Good 8 1068 -> 875 s, AWGN 3 1138 -> 1229 s
(seed 61 382 -> 485, the others level), AWGN 0 0/3 both (BUG-MCDPSK-TURN-REQUEST-STUCK-ON-RUNG, fixed
next).

## 2026-11-27 — fix(rx): an MC-DPSK control frame decodes at the end of its own span, not the longest data frame's

**Broken (BUG-MCDPSK-CONTROL-WAITS-DATA-SPAN):** in a compact MC-DPSK session (and on the MC-DPSK decoder of a
dual-listen OFDM session) the first slice after a chirp was sized for the longest compact DATA frame the
peer may send (`mcDpskControlPeekSamples`: 4 codewords at DBPSK, 340992 samples). A robust control
frame (TURN_REQUEST retry, TURNOVER on the request's waveform, DISCONNECT) is one v2 codeword at the
listener's rung, 175104 samples at 16-FSK-F; it was decoded 3.5 s after it ended. TNC Good 8 dB: every
robust TURN_REQUEST -> TURNOVER round trip measured 17.2 s.

**Changed:** `StreamingDecoder::mcDpskControlStageSamples` (streaming_ofdm_decode.cpp): the first slice
of a connected compact MC-DPSK sync is one control frame at the configured rung
(`getMinSamplesForCWCount(1)`); `decodeCurrentFrame` tries its first codeword
(`mcDpskCw0IsFrameHeader`). A frame header goes on to the v2 path and is delivered; anything else
marks the sync (`mc_control_stage_failed_sync_pos_`) and waits for the data-frame span exactly as
before. A control frame at another rung, or a data frame, loses nothing but one LDPC decode.

**Verified:** ctest 134/134. Robust round trip (R7's measurement) 17.2 s -> 10.1 s. TNC pingpong A/B vs
f0a3d6fb (sum of elapsed seconds, base -> fix): Good 8 seeds 61-66 2651 -> 2262, AWGN 3 61-63 1584 ->
1127, Good 15 61-63 561 -> 534, Good 3 61-63 1546 -> 1670; base 14/15 PASS (Good 3 seed 62 FAIL), fix
15/15, total 6342 -> 5593 s. GUI file gate (2 KB) vs f0a3d6fb: AWGN -5 dB seeds 61-63 422/422/422 s
both arms (MC-DPSK data unchanged), Good 3 dB 1341 -> 1507 s (seed 61 462 -> 583; the stage fired 0
times in that run, so fade divergence, not the change).

## 2026-11-27 — fix(protocol): the first TURN_REQUEST rides the waveform that has been answering it this session (link-control rule R7)

**Broken (BUG-TURN-REQUEST-OFDM-AT-FLOOR):** TNC pingpong, ITU Good 8 dB (baseline 7bbe78e8, 42 turns): getting
the turn averaged 35.1 s against 23.2 s for sending the message. Only 4 of 42 first OFDM TURN_REQUESTs were
answered. On a peak-limited transmitter the one-codeword OFDM control frames ride ~0-3 dB in-band at a
"Good 8 dB" link (LTS in_band 0.0-3.2 dB, EVM 1.6-4.9 dB in the logs), and both legs lose about half of
them: the request decodes and the OFDM TURNOVER is lost on the way back, or the reverse. Every lost first
request cost a full retry interval (`turnRequestRetransmitMs()`, 15.8-24.8 s) before R3 sent the retry
on MC-DPSK (17.5 s round trip): the recurring 33 / 43 / 49 s turns. Not the receiver's pre-LDPC false-lock
gate: a build that bypassed it on connected OFDM decoded none of the frames it would have rejected.

**Changed:** `link_control_plan.hpp` rule R7 (`turnRequestRobustIsFaster`): a first TURN_REQUEST rides
MC-DPSK when the expected time to the turn is shorter there: with p = the OFDM answer rate
(answered + 2) / (answered + lost + 3) (a prior that favours OFDM until it loses), OFDM costs
p x its round trip + (1 - p) x (retry interval + MC-DPSK round trip), MC-DPSK costs its round trip.
Only measured MC-DPSK round trips count (no estimate before the first robust answer). `Connection`
keeps the record (`TurnRequestRecord`: an OFDM attempt with no answer by the retry is a loss, a TURNOVER
answers the attempt on its own waveform and measures its round trip; counts decay 0.7 per first
request, so a session that rides MC-DPSK tries OFDM again within a few turns). Reset per session.

**Rejected first:** counting peer silence from the last DECODED frame for R3 (a chirp or a failed frame
no longer reset it): Good 8 dB, 6 seeds, 3147 s vs 2899 s - it sent more retries robust and several
sessions then stayed on MC-DPSK at ~60 s per turn.

**Verified:** ctest 134/134; CTest LinkControlPlan `rule7_turn_request_on_faster_waveform` and
WaveformFollow `test_turn_request_learns_the_faster_waveform` (both fail with the rule off). TNC pingpong
A/B vs 7bbe78e8 (sum of elapsed seconds, base -> R7): Good 8 seeds 61-66 2899 -> 2764, Good 12 61-63
920 -> 758, Good 15 61-69 1608 -> 1744 (61-63 532 -> 680, 64-69 1076 -> 1064), AWGN 3 61-63 1471 -> 1435;
all 30 runs PASS both arms, total 6898 -> 6701 s. R7 fired 0-4 times per session (never on AWGN 3).

## 2026-11-27 — fix(rx): a delivered group stamps its own anchor, so the receiver's ACK-length cap holds for structure-acquired groups

**Broken (BUG-DROP6-MFSK-UNHEARD):** GUI ITU Good 20 -> 6 dB, seed 65: the receiver delivered a
failed 4-frame group 3.9 s after its end and keyed a 6.8 s tone ACK (200 ms symbols) that ran past the
sender's 15.7 s RTO; the sender's resend went out over it (carrier sense cannot see a ~1 dB ACK) and
every later round overlapped the same way until the link was lost. The measured cap
(`toneAckSymbolMsCapSinceAnchor`) returns no cap when the last anchor stamp is older than the RTO, and a
group found by frame structure stamps none, so the cap read the previous chirp-anchored group's stamp.

**Changed:** `StreamingDecoder::finalizeBurstGroup` (streaming_burst_interleave.cpp) computes the group's
anchor from its geometry: back from the last member's end by N members, one full anchor and the
descriptor frame. `noteDeliveredGroupAnchorAbs` (streaming_decoder.hpp) stores it, replacing any stamp
inside the group (a late-join stamp names a later member and made the cap too long) and leaving a stamp
past the group's end (a newer group).

**Why it is correct:** the estimate is never later than the true anchor and at most one anchor
(1.2 s) earlier, so the cap can only be conservative (a shorter ACK rung), never let an ACK outlive the
resend.

**Verified:** ctest 134/134; `BurstStructureMemberAnchor` checks the implied anchor on both group
layouts (full-start: exact; descriptor layout: 1.2 s early). GUI A/B vs d975d8e9, 7 cases x seeds 61-67
(sum of elapsed seconds, base -> candidate): AWGN 3 784 -> 831, Good 5 1121 -> 1242, Good 8 861 -> 861,
Good 15 492 -> 492, Good 20 679 -> 653, AWGN 20 504 -> 506, drop6 1786 -> 1461 (seed 64 518 -> 224);
49/49 PASS both arms, total 6227 -> 6046 s. The ACK rung chosen per SNR bucket is the same in both arms
on AWGN 3 and Good 5 (their deltas are fade and decode timing, not the cap).

## 2026-11-27 — fix(rx): a late chirp hint no longer replays a delivered group; frame waits time out on stopped audio, not slow audio

**Broken (1, BUG-HINT-REPLAYS-DECODED-BURST):** the dual-listen chirp hint (the MC-DPSK decoder's
lock on a dual chirp, handed to the OFDM decoder) arrived after the OFDM decoder had already
delivered the group that chirp anchored. Its "already decoded" test read only the search floor,
which the burst path never advances (it moves the correlation cursor), so a structure-acquired
group was decoded and delivered a SECOND time: two ACKs, the outcome counted twice by the latent
and EVM rate windows. GUI ITU Good 8 dB seed 64 (one 4-frame group delivered twice 80 ms apart);
TNC marathon Good 10 dB seed 43 (the duplicate's ACK overlapped the sender's next group, which was
lost: ~20 s). 4 of 917 GUI bursts and 1 of ~240 TNC bursts in the recent A/B logs.

**Broken (2):** the decoders' frame waits timed out on WALL time: after a sync,
`max(5 s, airtime + 2 s)`; in an MC-DPSK burst continuation, airtime + 1 s. A feed slower than real
time (a decode backlog; ASAN CI) is late audio, not absent audio, and both decoders dropped the
frames they were waiting for: the Sanitizer job's StreamingMCDPSK listener-gate check failed
`turn_end=0, 0 samples held` (CI run 45951001275).

**Changed:** (1) `finalizeBurstGroup` records the delivered group's air span (N members + two
full anchors back from the cursor after its last member: the group start's own chirp and the
descriptor's) in `delivered_group_lo_abs_/hi_abs_`; `searchForSync` drops a hint inside it as well
as one behind the floor. (2) Both waits measure wall time from the last time the feed ADVANCED
(`sync_wait_fed_`, `mcBurstAudioStalled`), and the frame wait also times out once its budget's
worth of AUDIO has arrived. In real time the feed advances every block, so live behaviour is
unchanged; a stopped feed (end of a file, a stalled device) still ends the wait.

**Verified:** CTest `BurstStructureMemberAnchor` (new: a late hint into a delivered group, chirp at
the group start and chirp on the descriptor, the floor cleared) fails before (the decoder re-armed
a burst inside the delivered audio) and passes after; `StreamingMCDPSK` (new: the listener-gate
check with the feed 5x behind real time) reproduces the CI failure before (`turn_end=0, 0 held`) and
passes after. Full CTest 134/134. GUI gate, paired trees (d063b121 vs hint fix), seeds 61-67, 7.3 Hz:
AWGN 20 505 / 506 s, Good 20 671 / 681, Good 15 484 / 506, Good 8 897 / 884, Good 20 -> 6 dB drop
1396 / 1773 with one FAIL (seed 65: link lost after the crossing to 16-FSK-F, BUG-DROP6-MFSK-UNHEARD);
seed 65 re-run twice per arm: hint 175 / 200 s PASS, main 301 / 186 s PASS - fade alignment, not the
fix. No duplicate group in either arm (the event is ~1 in 200 groups). Both fixes together vs d063b121,
seeds 61-63, 21/21 PASS each: AWGN 3 342 / 321 s, Good 5 447 / 390, Good 8 331 / 316, Good 15 219 / 219,
Good 20 272 / 277, AWGN 20 218 / 216, drop 525 / 584.

## 2026-11-27 — tools: the TNC marathon's watchdog fits five sessions on a slow channel

**Broken:** `tools/tnc_scenario.py --scenario marathon` killed every ITU Good 10 dB run at the 1500 s
whole-scenario watchdog in session 4-5 (seeds 43-45, `RESULT=FAIL ... whole-scenario watchdog`)
although no step had stalled: five sessions there take ~2400 s.

**Changed:** `--timeout` defaults per scenario: 4000 s for marathon, 1500 s for the rest (an explicit
value still wins). The per-message/per-bulk timeouts remain the stall detectors.

**Verified:** seed 43, Good 10 dB, `--timeout 3200`: PASS, 5/5 sessions, 2436 s. The same run closed
BUG-FOLLOW-STAYS-MCDPSK-ON-GOOD-10DB as not reproduced (KNOWN_BUGS). High-speed spot check on main
d063b121: AWGN 20 3860 bps (seeds 45-46), Good 20 2760 / 3060 bps.

## 2026-11-26 — fix(rate): hold must pay - the EVM window demotes a held rung a lower one out-delivers

**Broken:** under `ULTRA_RATE_EVM` climb mode the window's measured frames could lift the latent
pick (climb), refuse an upward move that delivers less (climb must pay) and veto a DEAD rung (P <
0.10), but a held rung that was bad and not dead stayed: a 0/M crater moves the latent posterior about
one rung, so after a sudden drop the receiver kept commanding it. GUI ITU Good 20 -> 6 dB drop, seed
63 (candidate tree of 84e66262): seven QPSK R1/2 groups at 0-1/4 from 105 s while the window put R1/2
at P 0.29-0.31; the posterior went 12.2 -> 7.0 dB mean and held R1/2 until the sender's own escape
at 226 s, whose MODE_CHANGE then timed out four times (60 s) before the follow crossed to MC-DPSK.

**Changed:** `EvmRateSelector::demoteIfLowerPays` (evm_rate_selector.hpp), used as the last branch
of the climb-mode decision in `Connection` (after the dead-rung veto): when the window predicts a
rung below the latent pick to deliver more (long-run rate, success capped at kCapProb, dead rungs
excluded), command it. The same metric as climb-must-pay, so the two rules cannot flap.

**Verified:** GUI gate, paired trees (84e66262 vs candidate), 7.3 Hz, seeds 61-67, 70/70 PASS:
Good 20 -> 6 dB drop 1514 -> 1423 s (-6 %), Good 8 dB 798 -> 853 s (seed 66 alone +64 s; the rule did
not fire in it - fade alignment), Good 15 496 / 497 s, Good 20 667 / 647 s, AWGN 20 504 / 505 s. The
rule fired 10 times, all in drop runs, plus once at Good 8 (seed 62, 121 vs 119 s); never at 15-20 dB.
`EvmRateSelector` test `test_hold_must_pay_demotes_to_a_lower_rung_that_delivers_more`.

---

## 2026-11-26 — fix(arq): a one-frame round after a silent one carries a descriptor (BUG-LATENT-CRATER-ONE-RUNG)

**Broken:** above the bottom coherent rung, a wide-OFDM one-frame round that failed to decode drew no
answer. A singleton has no descriptor, so the receiver saw no group to grade; its anchored-burst
backstop (14.6 s after the anchor) is later than the singleton's resend (~8.7 s) and is withheld
(BUG-BACKSTOP-RACES-RTO). The sender holds its rung on silence by design (`escapeHasPeerEvidence`:
"the peer still hears the rung-independent descriptor and answers") - but a singleton carries none,
so it repeated an undecodable frame until the follow's 60 s patience crossed to MC-DPSK. GUI main,
ITU Good: chains of 7-8 silent singleton resends at QPSK R1/2 in 4 of 14 runs (~55-60 s each).

**Changed:** `Connection::appendSilentSingletonDescriptorPad` (policy
`connection_policy::silentSingletonCarriesDescriptor`): after a retransmission timeout with the peer
unheard (`rto_rounds_since_peer_ack_ >= 1`), a wide-OFDM one-frame DATA round at a rung above QPSK
R1/4 gets the existing addressed-away ULPAD frame and leaves as a two-frame group with a descriptor
(full anchor on the RTO path). Called from `flushBurstBuffer` and from `transmitFrameBatch` after the
RTO accounting. The descriptor decodes on the control profile well below the data rung, so the
receiver grades the crater and commands its rung, and a switch can ride the descriptor. A heard link
keeps descriptor-less singletons (no cost on clean channels); the bottom rung too (there silence is
the down-crossing's evidence, and an empty group's ACK would hold it off).

**Verified:** GUI gate, two trees side by side (main 97e64340 vs candidate), 7.3 Hz dial, seeds 61-67:
- ITU Good 20 -> 6 dB drop at 35 s, 12 KB: main 2438 s vs 1769 s (-27 %), 7/7 PASS both. Main's
  singleton chains: 7, 7, 8 rounds (seeds 61, 63, 64); candidate: none longer than one round.
- ITU Good 8 dB, 8 KB: 866 s vs 813 s (-6 %); main seed 65 had a 7-round chain (193 s vs 122 s).
- The pad fired twice in 14 runs; each time the receiver answered the padded round (7.4 s later in
  good8 s65) and the transfer went on.
- High speed, paired: AWGN 20 dB 3850/3850/3850 vs 3850/3850/3840 bps; ITU Good 20 dB 2400/2540/1900 vs
  2400/2540/1890 bps (seeds 42-44, 21 KB).
- ctest: `ConnectionAdaptive` (ULTRA_FAST=0) 937/937, `ConnectionPolicy`, `WaveformFollow` pass; three
  tests that pinned a one-frame resend above the bottom rung now expect the padded group.

---

## 2026-11-26 — test: StreamingMCDPSK listener-gate check keeps feeding audio after the turn

CI Sanitizer (linux), main push of 97e64340: `StreamingMCDPSK` failed "OFDM listener gate on an
MC-DPSK turn (not cleared): turn_end=0" - the MC-DPSK decoder never reported the turn's last frame
inside the clip's 2 s of trailing silence (the same commit passed on the branch run; ASAN runs the
test in 174 s). `processBuffer` works only on newly fed audio, so a decode that falls behind the feed
stops when the clip ends. The test now keeps feeding silence (up to 20 s) until the turn completes,
as a receiver keeps hearing audio; the assertions are unchanged. `ctest -R StreamingMCDPSK` passes.

## 2026-11-26 — gate: the GUI scenario ceiling budgets for MC-DPSK near the OFDM floor

`tools/gui_qso_scenario.sh` sized its default `--exit-after` from the expected rung (16QAM R1/4) with a
250 bps floor, whatever `--snr-db`: at ITU Good 3 dB a 2 KB run got 218 s, and 8 of 10 runs (main and
candidate alike) were FAIL `process_exit_before_pass` while still transferring - an auto session
there runs MC-DPSK or crosses between waveforms at ~25-90 bps (2 KB in 245-664 s). Below the class's
OFDM entry floor + 3 dB (AWGN 5.5, Good/Poor 8, Moderate 17) the budget now assumes 25 bps (2 KB:
1297 s); above it nothing changes (218 s). A PASS still exits on the success poll.

---

## 2026-11-26 — revert: the 12 ms fading ACK edge back to 8 dB (GUI gate)

e48fa196 moved the 12 ms tone-ACK rung's fading edge from 8 to 12 dB on a TNC loss measurement. The
GUI gate (two real `ultra_gui -sim` stations, ITU Good, 7.3 Hz dial, 8 KB, seeds 61-67, paired runs
side by side) found it 15 % slower at 15 dB: 576 s vs main's 500 s. The same build with only the
edge back at 8 dB: 496 s vs a main rerun's 496 s, seed by seed within 0-1 s on six of seven. Main's 12 ms
ACKs at a 12-14 dB reading lost 0/17 on the GUI. At 8 dB the arms sit within main's own A/A spread
(main twice: 806 / 758 s; seed 66 166 vs 90 s). The other three fixes of e48fa196 stay.
`kAck12msFadingEdgeDb` = 8, ToneBurstAckPayload expectations restored; BUG-ACK-12MS-EDGE-ON-FADING
back to open. All runs PASS (56 GUI sessions).

---

## 2026-11-26 — fix: tone ACK length from the measured channel, capped by the time actually left

Three tone-ACK changes and one follow change, shipped together because the staircase change alone
regressed (below) and the spell-window cap is what brought it back to level. (The 12 ms edge change
was reverted the same day on the GUI gate, entry above.)

**BUG-ACK-STAIRCASE-UNMEASURED-FADING (fixed).** The staircase's fading column was a median over the
last 5 frames' fading indices, and an MC-DPSK frame (no fading measurement) entered it as 0.0 = AWGN:
after an MC-DPSK spell the first OFDM group's ACK was sized on the AWGN column (TNC Good 8 dB seed 506:
fading 0.385 at 1.1 dB, a 25 ms ACK, lost). Now an unmeasured frame (NaN, `modem_protocol_binding.hpp`)
is skipped: the column is the median of the MEASURED indices (`tone_ack_staircase.hpp` `fading_idx_`).
The TNC's frame.rx JSON writes `"fading":null` for it.

**BUG-ACK-12MS-EDGE-ON-FADING (fixed).** The 12 ms rung's fading edge was +8 dB (bench, channel SNR).
Measured on the scale the staircase reads (the receiver's OFDM broadband reading, ~6000 TNC ACKs
matched to the sender's armed monitor): 12 ms lost 15 % at a 10-12 dB reading, 9 % at 12-14, 0/13 at
>= 14; 25 ms lost 3-5 % at 6-10. 12 ms saves 0.44 s of air and a lost ACK costs a round (10-16 s), so it
pays only from a 14 dB reading: `kAck12msFadingEdgeDb` = 12 (+ the 2 dB margin).

**BUG-ACK-OUTLIVES-RESEND (fixed).** The receiver's ACK cap (BUG-RTO-SHORTER-THAN-PEER-ACK) assumed
the ACK starts a fixed decode margin after the burst; a receiver decoding behind live audio keys it
later. TNC Good 8 dB seed 502: decode 3.7 s behind, a 6.8 s ACK, the sender's resend at 17.0 s - the
ACK straddled the armed monitor's end and was dropped. With the two fixes above (longer ACKs on fading)
200 ms ACKs at 8 dB lost 11/24 vs 0/10. Now, before keying, the frontend re-caps the symbol length
from the audio time since the group's start (`msSinceLastGroupAnchor`, which includes decode backlog)
against the sender's committed RTO: `connection_policy::toneAckSymbolMsCapSinceAnchor`, the RTO
published by `publishToneAckAirtimeCap` (`toneAckPeerRtoMs`, only for a group-sized wideband OFDM ACK:
elsewhere the anchor is an older group's). GUI (`app.cpp`) and TNC (`ultra_tnc.cpp`).

**BUG-FOLLOW-SPELL-WINDOW-UNBOUNDED (fixed).** After a down-crossing the MC-DPSK spell's small-window
period (`followFallbackSmallWindowMs`, a ski-rental T*) had no upper bound: 5-25 min (a 38 B/s OFDM
spell: ~280 s), during which a link sitting at MC-DPSK level ran one-frame rounds at ~70 % of the full
window's rate (TNC Good 8 dB seed 511: 52 B per DQPSK round). Bounded by `kFollowPatienceMs`, the
down-crossing's own patience.

**Verification.** CTest ConnectionPolicy (cap: unknown inputs, stale anchor, agreement with
`deferredToneAckCannotEndBeforeResend` over 0-14 s, seed 502's 10.4 s -> 100 ms), ToneAckStaircase
(seed 506 repro; no-measurement stays AWGN), ToneBurstAck*, WaveformFollow, ConnectionAdaptive: pass.
TNC short, Good, 0 Hz, seeds 501-524, three paired arms vs 3f4b82e9 (144 sessions, all PASS):
staircase + cap without the spell bound 8 dB 1.13x (t 3.0, slower: more MC-DPSK time, 183 vs 83
MC-DPSK ACKs), 15 dB 0.97x; **shipped set 8 dB 1.01x (t 0.2), 15 dB 0.98x (t -0.5)**, 200 ms ACK loss
at 8 dB 4/22 -> 1/22, 100 ms 1/68 -> 3/84. Neutral on time, fewer lost long ACKs.

---

## 2026-11-26 — fix: an MC-DPSK end-of-turn ACK no longer waits on the OFDM listener's air gate

**BUG-LISTENER-GATE-HOLDS-MCDPSK-ACK.** In an MC-DPSK session every end-of-turn tone ACK was held up to
its ~5.5 s deferral budget. The dual-listen chirp hint hands each MC-DPSK burst's dual-chirp lock to
the OFDM listener (`noteExternalChirpAnchor`); its accepted full anchor arms a provisional air gate
(the longest OFDM turn after an anchor) that only an OFDM decode clears, and the ACK's air-end is the
max over both decoders. TNC ITU Good 8 dB seed 511: one-frame DQPSK rounds of 14.8 s, ~5.5 s of them
this hold; the 900 B block missed its 240 s step (the second "323/1223 B" mechanism). Fix: a frame
that completes the peer's physical turn on one decoder drops the other decoder's provisional gate
(`StreamingDecoder::notePeerTurnCompletedElsewhere`, from `modem_dual_listen.cpp`; the backstop the
gate's anchor armed is disarmed on the decode thread). An exact (descriptor/marker) air end is left
alone. Half-duplex: a peer whose turn ended sends nothing more until it hears the ACK or times out.
GUI and TNC alike (engine path).

**Verification.** CTest StreamingMcDpsk: an MC-DPSK decoder + OFDM listener pair wired as the engine
does; at the turn's end the listener held 202368 samples (4.2 s), 0 after the clear (the unfixed arm
of the same test reproduces the hold); CTest 130/130. TNC short, Good, 0 Hz, seeds 501-524: deferred
ACKs 131 -> 17 (mean budget 5.3 -> 3.6 s), one-frame MC-DPSK rounds 14.8 -> 9.7 s (seed 515);
PASS 47/48 vs 48/48 (2f5d8174) and 45/48 (ff29f397); time vs ff29f397 1.03x at 8 dB (t 0.7), 1.01x at
15 dB (t 0.2): neutral. The one failure (seed 515) is BUG-TNC-BUFFER0-NOT-REPORTED (a lost ACK of a
delivered object's OFDM burst), untouched by this fix. TNC sweep 28 at the 7.3 Hz dial (seeds 455-456, 7 scenarios x AWGN 3/10,
Good 8/15, Moderate 16): 70/70 PASS (sweep 27 on the same seeds: 70/70).

**Rejected (A/B, not shipped): unmeasured fading kept out of the ACK staircase's median**
(BUG-ACK-STAIRCASE-UNMEASURED-FADING, KNOWN_BUGS): 46/48 vs 48/48, 15 dB 1.10x vs 2f5d8174 (1.02x vs
ff29f397), more 3.4 s ACKs and no fewer expired ACK windows. Patch in `git stash` ("stair rejected").
**Not reproduced:** BUG-FIRST-OFDM-FRAME-LTS-CFO (6/6 seeds of its repro certify exactly 7.30 Hz).
**Note on the A/B baseline:** the 2f5d8174 arm's 15 dB run was fast against both later candidates
(1.09-1.10x) but not against ff29f397 (0.93x): treat single-arm 15 dB ratios of +-10 % as noise here.

---

## 2026-11-26 — fix: a waveform crossing no longer restarts an in-flight message from byte 0

**BUG-OBJECT-REGRID-RESTARTS.** Every waveform crossing or geometry change re-fragmented an in-flight
text (0x04) or binary (0x05) object from byte 0, and the move-epoch change made the receiver drop the
prefix it held. At ITU Good 8 dB the link crosses every 30-40 s, and a 900-byte TNC block (18 MC-DPSK
fragments) restarted at each crossing and never completed: the "323/1223 B" stall (323 = 1+12+60+250,
no byte of the 900 B block), 11 of 120 sessions in the 2026-11-25 CFO A/B, 0 in the genie arm only
because its trajectory crossed less. Files never had it: FILE_DATA carries offsets.
Fix (wire change): `PayloadType::OBJECT_RESUME` `{0x06, type, id, offset24 BE, wire bytes from offset}`
(`file_transfer.hpp`). The sender counts the fragments ARQ retired in order (`acked_fragment_count_`,
a contiguous delivered prefix; per message token, since one batch can hold several messages) into
`OutboundMessageTxRecord::confirmed_wire_bytes`, and the re-queue sends the rest
(`outboundMessageAttemptWireBytes`, `connection.cpp`). The receiver keeps an identified prefix across
the epoch change (`rx_resume_stash_`) and stitches the resume at its offset
(`connection_handlers.cpp`); an id already delivered becomes a duplicate; a resume without its prefix
becomes `kUnresumableObjectMarker` (0xFF) and is discarded, logged at ERROR, never delivered short.

**BUG-FRAGMENT-ROUTED-AS-FILE.** `handleDataPayload` offered every fragment to the file layer first, so
a middle fragment of a text/binary object whose first byte read 0x01-0x03 was taken as FILE_* and cut
out: the block was delivered short (~1.2 % per fragment of random binary, ~19 % of an 18-fragment
block; ASCII never hits it). Inside an object's reassembly (no file being received) a fragment is now
content.

**Verification.** CTest ConnectionAdaptive `test_binary_geometry_regrid_resumes_from_confirmed_prefix`
(resume offset, stitched delivery exactly once, duplicate suppressed, orphan not delivered; fails with
either fix disabled); CTest 130/130. TNC short scenario, ITU Good, 0 Hz dial, seeds 501-524 vs the
committed build (ff29f397): **48/48 PASS vs 45/48** (8 dB 24/24 vs 21/24, 15 dB 24/24 both); resume
fired in 21 sessions, no orphan. Time over both-pass seeds 1.08x at 8 dB (t 1.6), 0.93x at 15 dB
(t -1.5): no significant change (seed 501 +129 s came from a different crossing trajectory, the
resume itself fired correctly). TNC sweep 27 at the 7.3 Hz dial (seeds 455-456, 7 scenarios x AWGN 3/10, Good
8/15, Moderate 16): 70/70 PASS, 14 resumes, no orphan.

**Rejected (A/B, not shipped): a certifying OFDM frame always applying its CPE reading** (closing the
3-sigma confirm band of BUG-CONTROL-CFO-CERT-PRECISION): 5/24 wrong certificates at 8 dB vs 0, paired
time 0.86/0.84 vs 0.87/0.84. The readings' ~0.6 Hz sigma on fading is too coarse to replace the prior
outright; the principled step is an inverse-variance combination, which needs the prior's sigma in
CFOTracker. Patch kept in `git stash` ("fix5 rejected"). The 2026-11-25 fix's 7.3 Hz sweep 26
(seeds 453-454, 7 scenarios x 5 conditions): 70/70.

---

## 2026-11-25 — fix: four ways a session's CFO went wrong and stayed wrong

A TNC A/B at a 0 Hz dial (ITU Good 8 and 15 dB, seeds 501-524) against a genie arm with the sync
CFO forced to the truth showed the CFO estimate costing 10-16 % of session time and 4 of 24
sessions at 8 dB. Four causes, fixed together:

**BUG-HANDSHAKE-CFO-SEED-STALE.** setConnected seeds the session CFO from `peer_cfo_hz_` inside the
delivery of the CONNECT / CONNECT_ACK, but the engine saved each frame's CFO after delivering it:
every session was seeded from the frame before (the responder's PING, the initiator's PONG). TNC
Good 15 dB, 7.3 Hz dial: a 0.71-correlation PING read 5.95 Hz and became the reference. Now saved
before delivery, from decoded frames only (`modem_dual_listen.cpp`).

**BUG-SESSION-CFO-SINGLE-CHIRP.** That one reading was the uncertified session's reference, and the
1 Hz connected clamp defended it against every later chirp (three 7.30 Hz anchors at corr 0.88-0.98
rejected, no OFDM group for 250 s); every 0/N group restored it. Until a decoded group certifies, the
clamp's reference is now the median of the session's last five trusted chirps
(`CFOTracker::noteTrustedChirp` / `clampReference`). One phantom no longer outvotes the rest.

**BUG-PEER-CFO-ZERO-SENTINEL.** Both seeding sites skipped a peer CFO with |CFO| <= 0.01 Hz, so a
session between rigs within a fraction of a hertz (the common case on air; every gate since
2026-11-08 runs at 7.3 Hz) had no reference: the dual-listen OFDM decoder adopted one weak light-LTS
sync's own reading (corr 0.59 on fading, 1.9 Hz) and a control frame certified it. Now an explicit
`peer_cfo_known_` flag.

**BUG-CONTROL-CFO-CERT-PRECISION.** A decoded OFDM control frame certified the CFO it ran at, and a
certified prior is never LTS-corrected. With the per-symbol pilot CFO tracker off, that CFO is just
the prior: CPE correction lets an R1/4 codeword decode ~2 Hz off. New `src/ofdm/cpe_cfo.hpp`: each
data symbol's pilots against the frame's full-band LTS snapshot, unwrapped; the least-squares slope
is the frame's residual CFO and the regression residuals its standard error. A control frame's CPE
reading corrects the certified value when significant (t, K-2 df, 3 sigma), and the frame certifies
only when sigma_cpe <= max(sigma_LTS, 1 mHz) — then the certificate blocks an LTS-detectable
correction no more often than the LTS's own 0.27 % false-alarm rate — and only a value it confirms
(the reading applied, or inside 3 sigma: sweep 24 certified a -6.60 Hz prior on a -7.30 Hz link from
a -0.60 +- 0.16 Hz reading, 3.75 sigma but below t(5) = 5.2). Otherwise the value stays uncertified. Used only on decoded frames: a false lock reads +-10 Hz.

**Verification.** CTests: DualListenEngine (seed is the CONNECT's own CFO; a 0 Hz CONNECT is a
measurement — both fail without their fix), StreamingSignalPolicy 147/147 (pool: 128/129 with it
disabled), LtsCfoUpdate §5 (CPE slope unbiased, sigma calibrated: 0.30 % beyond t*sigma at K = 7,
0.33 % at K = 28), StreamingConfig 160/160. Forced 1.5 Hz error on AWGN: 28/51-symbol frames read
-1.50 +- 0.01 Hz. TNC A/B, dial 0 Hz, ITU Good, seeds 501-524, short scenario (paired elapsed ratio
vs the old build, t):

| arm | 8 dB PASS | 8 dB ratio | 15 dB PASS | 15 dB ratio | sessions with a wrong certificate (8 / 15) |
|---|---|---|---|---|---|
| old build | 19/24 | 1 | 24/24 | 1 | 4 / 5 |
| + seed order + chirp median | 22/24 | 0.98 (-0.3) | 24/24 | 1.03 (0.3) | 4 / 8 |
| + zero sentinel | 23/24 | 0.84 (-2.6) | 24/24 | 0.89 (-1.6) | 2 / 1 |
| + CPE certificate, no confirm rule | 21/24 | 0.90 (-1.3) | 24/24 | 0.79 (-3.3) | 0 / 0 |
| + confirm rule (shipped) | 21/24 | 0.87 (-2.1) | 24/24 | 0.84 (-2.6) | 0 / 1 |
| genie (true CFO forced) | 23/24 | 0.90 (-1.5) | 24/24 | 0.84 (-2.6) | 0 / 0 |

The shipped build's three 8 dB failures are not CFO (certificates within 0.1 Hz): seed 506 fails at
~180 s in the genie arm too ("ALPHA never reported BUFFER 0", BUG-TNC-BUFFER0-NOT-REPORTED), 504 and
524 stall at 323/1223 B like five of the old build's failures (11 such stalls over the five non-genie
arms, none in the genie arm). Its one wrong certificate (15 dB seed 506, BRAVO, 1.05 Hz on a 0 Hz
link) passed the confirm rule at 2.96 sigma (CPE -0.71 +- 0.24 Hz): see BUG-CONTROL-CFO-CERT-PRECISION.
TNC sweep 25 (seeds 451-452, dial 7.3 Hz, all scenarios): 70/70 PASS, 351 control certificates, 9 kept
uncertified. TncScenario CTests 4/4. The chirp-median clamp never fired at the 0 Hz dial; it
is for the phantom-seed case (7.3 Hz, ITU Good / Moderate).

## 2026-11-25 — cleanup: four rate-policy helpers without a caller deleted

`calibrationAnchorDbFor`, `rungClassAnchorDb`, `maxValidatedCoherentRate` and `qam16R34Enabled`
(`ULTRA_QAM16_R34`) lost their last production callers with R10/R14 (waveform_selection.hpp). CTest
ConnectionPolicy's knob checks went with them; its structural check that 16QAM R3/4 is never
connect-selectable stays (`test_qam16_r34_not_connect_selectable`). A stale escape comment that
described the deleted re-climb cooldown is corrected. No behaviour change: CTest 130/130; TNC sweep 23
(seeds 447-448): 70/70 PASS.

## 2026-11-25 — fix: a failed OFDM probe no longer resets the MC-DPSK rung ladder

**What broke (BUG-OFDM-PROBE-PUNISHES-MCDPSK-RUNG).** With an up-crossing commanded, the receiver's
MC-DPSK decoder locks the peer's OFDM burst chirp, fails it at every constellation and reports an MC-DPSK
frame lost at an unknown rung. `noteRxMcDpskFrameLost(-1)` scored it against the commanded rung: each
failed OFDM probe also dropped a DQPSK probe to 16-FSK-F and doubled the next probe's wait (TNC ITU Good
8 dB seed 425: 16-FSK-F for 400 s).

**What changed.** While `rx_command_.upCommanded()`, an unattributed loss is no rung evidence (logged,
ignored). Outside that window it still counts.

**Verification.** CTest 130/130; WaveformFollow `test_ofdm_probe_does_not_punish_mcdpsk_rung` fails with the
fix disabled. TNC A/B, same seeds and binaries otherwise: unattributed losses 52 -> 2, up-crossings
107 -> 85. Elapsed (paired ratio cand/base, n): ITU Good 8 dB short 0.94 (20), bulk 1.00 (20); AWGN 3 dB
short 0.95 (10), bulk 1.04 (10) - none significant (|t| <= 1.5). PASS 58/60 vs 60/60: one candidate
failure is unrelated (the fix never fired; a reverse 40 B reply waited out the cross-down patience on a
~5 dB OFDM link), the other near-floor variance (seed 428, base 220 s / cand 402 s). A correctness fix
with neutral throughput. TNC sweep 22 (seeds 445-446): 70/70 PASS.

## 2026-11-25 — cleanup: the legacy SNR-anchor authority ladder is deleted (R14)

**What was there.** `updateRxAuthorityCommand` ran the latent selector (default since 2026-08-01) and
returned; the ~320 lines after it - the legacy SNR-anchor ladder with its two-crater rule, climb dwell,
crater penalties, EMA hold, dense fast demote, EVM demote and goodput-graded crater - ran only with
`ULTRA_LATENT_RATE=0`. The fade-averaged verdict-SNR ring and sticky fading class before the latent
branch fed only that ladder, and the group EVM the modem handed the protocol (`setBurstEvmObservation`)
was read only by its EVM demote. CTest RxAuthority pinned `ULTRA_LATENT_RATE=0`, so ten of its cases
tested the dead path.

**What changed.** All of it deleted (~1,100 lines net), with `ULTRA_LATENT_RATE`, `ULTRA_RX_EMA_HOLD`,
`ULTRA_DENSE_FAST_DEMOTE`, `ULTRA_EVM_DEMOTE`, `ULTRA_EVM_DEMOTE_CONFIDENT`, `ULTRA_CRATER_GOODPUT_GRADE`
and the ten legacy RxAuthority cases; the suite (12 cases) now runs the production selector. No behaviour
change on a default build.

**Verification.** CTest 130/130 (RxAuthority 12/12). GUI ITU Good 15 dB 21 KB seeds 41-44:
1980/2020/1510/1690 bps vs 1980/2030/1630/1590 before (mean 1800 vs 1808), 4/4 PASS. TNC sweep 21
(seeds 425-426): 68/70 - both failures waveform-follow flapping at the floor (ITU Good 8 dB short: 11
crossings; AWGN 3 dB bulk: OFDM 160 s then down), the open crossing-zone class
(BUG-HOP-DESCRIPTOR-DROPS-WARM-TIMING notes), not the rate selector.

## 2026-11-25 — cleanup: RateController replaced by a pure one-rung step

**What was there.** After R10 the sender-side `RateController` (rate_controller.hpp, 299 lines: an EMA
walk, climb streaks, an ssthresh ceiling, two env knobs) served the stuck-frame escape alone, through
`isAtFloor` and `moreRobustRung`; `noteRungFailed` set a ceiling that nothing read any more.

**What changed.** `moreRobustOfdmCodeRate` (waveform_selection.hpp) steps R3/4 -> R2/3 -> R1/2 -> R1/4
and returns its input at the floor or off the ladder - exactly the old `isAtFloor`/`moreRobustRung`
pair on the default ladder. The class, CTest RateController (260 lines) and `ULTRA_RATE_CLIMB_STREAK` /
`ULTRA_PROMOTE_EMA_CARRY` are deleted; CTest WaveformPolicy covers the step. No behaviour change.

**Verification.** CTest 130/130 (WaveformPolicy 179/179). TNC sweep 20 (seeds 423-424): 70/70 PASS.

## 2026-11-25 — cleanup: ULTRA_RX_RATE_CMD removed; the WAITING-REBASE voice is unconditional

**What was there.** After R10 the knob (default on since 2026-07-05) gated only the WAITING-REBASE voice
(rung_cmd=3 on a NACK: the unanchored receiver asking for the era base) - its emission, the sender's
acceptance and its consumption. ConnectionAdaptive pinned it OFF for the whole binary (one test turned
it on), so the voice was tested in one case and the rest of the suite ran without it.

**What changed.** The knob and `rx_rate_cmd_enabled_` are deleted; the three gates are unconditional.
ConnectionAdaptive, RxAuthority and the payload test no longer set it; `tools/qso_sweep.sh` no longer
turns it off. The tone-ACK constants header gains a current-state note (the CRC always covers the rung
bits). No behaviour change on a default build.

**Verification.** CTest 131/131 (ConnectionAdaptive 922/922 with the voice on throughout). TNC sweep 19
(seeds 421-422, 7 scenarios x 5 channels): 70/70 PASS.

## 2026-11-25 — cleanup: receiver rate authority is permanent; the sender-side rate walk is deleted (R10)

**What was there.** The receiver has commanded the rung on every group ACK since 2026-07-05
(`ULTRA_RX_RATE_AUTHORITY`, default on). The sender-side walk it superseded stayed behind its `=0` opt-out:
`applyAdaptiveRateFeedback` (388 lines: EMA walk, QAM16 climb hop, crest walks, cooldowns),
`maybeApplyRxRateCommand` + `updateRxRateCommandFromGroup` (the relative DOWN-hard command - its two ACK
bits were overwritten by the absolute rung word on every ACK), `maybeTroughAmnesty`, and
`maybeCollapseEscape` (returned on its first line under the authority since 2026-11-12). The main
connection test binary pinned the authority OFF, so ConnectionAdaptive's 900+ checks ran the legacy walk,
not the shipped path.

**What changed.** The knob and those paths are deleted (~900 lines of production code), plus the
write-only QAM16 climb state (`noteQam16Demoted`, six streak/cooldown members) and nine env knobs read
only there (map 9f). The codec's CRC span is the production span unconditionally. ConnectionAdaptive now
runs the authority: the three descriptor/hold tests trigger their rate move through
`maybeObeyAuthorityCommand`; the hold-geometry test became `test_commanded_rate_move_keeps_the_message`
(a receiver-commanded move regrids the message and must not fail it, BUG-MESSAGE-ABANDONED-ON-FOLLOW-FLAP);
the three relative-command tests, the collapse-escape checks and CTest Psk8Climb went with their code.
`tools/qso_sweep.sh` no longer sets the knob (`ULTRA_LOCK_RATE=1` still pins its rate).

**Behaviour.** None intended: every deleted path was unreachable with the authority on.

**Verification.** CTest 131/131 (ConnectionAdaptive 922/922 under the authority, WaveformFollow
245/245). TNC sweep 18 (seeds 419-420, 7 scenarios x 5 channels): 70/70 PASS.

## 2026-11-25 — fix: handshake carrier sense hears the peer; ACK length cap counts the frames answered

**What broke.** (1) Two stations calling each other overlapped their CONNECT retries on every round
(BUG-SIMULTANEOUS-CALL-FADING): the retries' listen-before-talk asked the energy CCA, which is OFDM-only
and reads idle for every handshake frame, so it never heard the peer. (2) A tone ACK answering a resend
delivered frame by frame was capped for the previous 8-frame burst and ran past the one-frame resend.

**What changed.** CONNECT retries listen before talking like PING retries (`connect_defer_ms_`, bounded by
one retry interval); both use `Connection::handshakeChannelBusy` = keyed, energy CCA, or a chirp the decoder
locked within one CONNECT airtime (`setRxActivityQuery` -> `ModemEngine::rxSignalActive`). The ACK cap's
frame count is the group size when one arrived since the previous ACK, else the DATA frames delivered
since then, else one.

**Verification.** CTest 132/132 (ConnectionAdaptive 959/959: `test_connect_retry_listens_before_talking`,
`test_connect_retry_hears_the_peer_through_the_decoder`, both fail with their hold disabled). TNC
simultaneous 20/20 across four channels x five seeds (two of them failed before). TNC sweep 17 (seeds 417-418, 7 scenarios x 5 channels): 70/70 PASS.

## 2026-11-25 — fix: MC-DPSK control replies ride the request's more robust rung

**What broke.** An MC-DPSK DISCONNECT ack went out at the answering station's data rung (DQPSK) while
the closer's request had arrived at 16-FSK-F; an LDPC control codeword at DQPSK is ~1 dB weaker than
the turbo data frames that rung was chosen for, and the closer decoded none (BUG-MCDPSK-CONTROL-REPLY-RUNG).

**What changed.** `DecodeResult::decoded_mcdpsk_mod` (set in `decodeMCDPSKFrame`) travels with the
arrival waveform (`ModemEngine::setRxFrameWaveformCallback(bool, Modulation)` ->
`ProtocolEngine::noteRxFrameMcDpsk`); the connection keeps it beside the stored arrival flags (last
frame, pending turn request, DISCONNECT being acknowledged). Link-control rule R6: in an MC-DPSK session
a DISCONNECT ack / TURNOVER rides the more robust of its own rung and the request's.

**Verification.** CTest 132/132 (LinkControlPlan 28/28 with R6). TNC AWGN 3 dB short seed 407: FAIL ->
PASS (R6 fired 3x). TNC sweep 15 (seeds 413-414, 70 runs): 69/70; the failure is a pre-session
call collision (BUG-SIMULTANEOUS-CALL-FADING: both stations heard each other's PING and both sent CONNECT).

## 2026-11-24 (night) — cleanup: retired experiments and dead decoder code (state machine slice 6)

**What was deleted** (decided-dead items from docs/REMOVAL_BACKLOG.md, plus one of today's own):
- R12 retired rate experiments: the goodput rate controller (`goodput_rate_controller.hpp`, its CTest and
  the `ULTRA_GOODPUT_RATE` path), `ULTRA_TRUST_LADDER_PICK`, `ULTRA_RUNG_DWELL_MS` with
  `rx_auth_last_change_*` and `kCatastrophicDwellBypassCraters`, and `ULTRA_ADAPTIVE_RTO` with the
  `adaptive_floor` parameter of `updateRTO`. All default-off and off every default path.
  `snapRungIndexUpToEnabled`, the one live helper in the goodput header, moved to waveform_selection.hpp.
- R20 `OFDMDemodulator::Impl::huntForCodeword` (no callers); R13 `interpolateChannel` with
  `buildInterpolationPhasors`, its two N×N phasor tables (built at every setup for nothing) and four
  scratch buffers. `interp_table` / `buildInterpTable` (the live linear interpolation) kept.
- Tried and REVERTED: deleting the dual-listen chirp hint. Sweep 13 without it lost two transfers'
  final ACKs to one-frame resends the OFDM decoder never found (KNOWN_BUGS BUG-CHIRP-HINT-UNVERIFIED).
- Fixed alongside: a receiver-commanded rung applied at its MODE_CHANGE ACK keeps the receiver-command
  provenance, so it no longer spends a message's regrid allowance (sweep 14, Good 15 dB seed 412).
- Fixed alongside: the tone-ACK length cap now uses the burst being answered
  (`tone_ack_burst_frames_`, any group size) - a one-frame resend with unproven geometry kept the cap at
  the previous 8-frame burst and a 6.8 s final ACK ran past the sender's 8.2 s resend.

**Size.** Since 78af254c: 21 files, +131 / -1368 lines (the hint kept). Connection since 8902cead:
fields 261 -> 246, booleans 82 -> 69, lines 15319 -> 15047.

**Verification.** CTest 132/132 (GoodputRateController removed with its controller). TNC sweep 14 (seeds
411-412, 70 runs): 69/70; the failure was the MODE_CHANGE provenance case fixed alongside, re-run PASS.

## 2026-11-24 (night) — refactor: session close state (state machine slice 5)

**What changed.** The ten loose close fields of `Connection` (disconnect_frame_, disconnect_retry_count_,
disconnect_retransmit_ms_, disconnect_pending_, disconnect_pending_ms_, disconnect_ack_retransmit_ms_,
disconnect_ack_epoch_elapsed_ms_, disconnect_ack_repeat_count_, disconnect_ack_frame_,
disconnect_ack_mcdpsk_) are one aggregate, `CloseState` (`src/protocol/close_state.hpp`): the CLOSER side
and the ANSWERING side, each with its own reset. Five hand-written reset blocks are now
`close_.resetAnswering()` (2) and `close_.reset()` (3). Behaviour-identical. Since 8902cead: Connection
fields 261 -> 247, booleans 82 -> 69, lines 15319 -> 15258.

**Verification.** CTest 133/133. TNC smoke sweep 12 (seeds 407-408, 70 runs): 67/70; none from the
slice: AWGN 3 dB bulk (BUG-OFDM-FLOOR-STAYS-MCDPSK), ITU Good 8 dB short (slow MC-DPSK on fading) and
AWGN 3 dB short, a close whose MC-DPSK ACK rode a rung the closer could not decode
(BUG-MCDPSK-CONTROL-REPLY-RUNG, new, pre-existing).

## 2026-11-24 (night) — refactor: half-duplex data-turn state (state machine slice 4)

**What changed.** The six loose turn booleans of `Connection` (local_data_turn_,
peer_data_turn_requested_, local_turn_request_pending_, yielded_data_turn_waiting_for_peer_data_,
data_turn_yield_pending_, received_peer_data_since_connect_) are one class, `DataTurn`
(`src/protocol/data_turn.hpp`). The grouped writes are named transitions - `acquire()` (TURNOVER
received), `yieldToPeer()` (TURNOVER sent), `initiatorHandOver()`, `reset(local_holds)` (three
identical session-reset blocks) - and the single updates setters. Behaviour-identical; the turn
timers stay in Connection. Since 8902cead: Connection fields 261 -> 252, booleans 82 -> 71.

**Verification.** CTest 133/133 (new DataTurn 5/5). TNC smoke sweep 11 (seeds 405-406, 70 runs): 70/70.

## 2026-11-24 (night) — refactor: waveform agreement state (state machine slice 3)

**What changed.** The nine loose crossing fields of `Connection` (crossing_probe_active_,
crossing_probe_rx_side_, crossing_return_mod_, crossing_probe_revert_ms_, crossing_launch_ack_valid_/
seq_/mask_, rx_crossing_apply_pending_, rx_crossing_word_, rx_dual_up_commanded_) are two classes in
`src/protocol/waveform_agreement.hpp`: `CrossingProbation` (None / Sender / Receiver, the rung left,
the receiver's revert countdown, the launching ACK) and `RxCrossingCommand` (the receiver's stamped
command, pending or dual-listen up). About 30 write sites became named transitions; a sender and a
receiver probation can no longer coexist. Behaviour-identical (each transition writes what its site
wrote). `Connection` member declarations 261 -> 257 since 8902cead.

**Verification.** CTest 132/132 (new WaveformAgreement 15/15; WaveformFollow 248/248, ConnectionAdaptive
953/953 unchanged). TNC smoke sweep 10 (seeds 403-404, 70 runs): 70/70.

## 2026-11-24 (night) — refactor: link-control TX plan (state machine slices 1-2)

**What changed.** `src/protocol/link_control_plan.hpp` holds the five link-control rules as one pure
function (`planControlTx` over `LinkFacts` + `ControlEvent`): R1 reply on the request's waveform, R2
close during an unconfirmed up-crossing, R3 TURN_REQUEST retry into silence, R4 last useful DISCONNECT
retry robust, R5 MC-DPSK close step-down; `peerMcDpskDecoderModulation` replaces the robust-rung logic.
Every one of the 13 call sites in connection.cpp / connection_handlers.cpp now asks the plan
(`Connection::linkFacts`, `answerOnArrivalWaveform(kind, ...)`). Behaviour-identical by construction.

**Verification.** CTest 131/131 (new LinkControlPlan 20/20; WaveformFollow 248/248, ConnectionAdaptive
953/953 unchanged). TNC smoke sweep 9 (seeds 401-402, 70 runs): 67/70; none of the plan's rules fired in
the three failures - AWGN 3 dB bulk (BUG-OFDM-FLOOR-STAYS-MCDPSK), ITU Good 8 dB short (slow MC-DPSK on a
harsh fading draw, two failed up-crossings) and simultaneous (BUG-SIMULTANEOUS-CALL-FADING, new).

## 2026-11-24 (evening) — fix: rate flapping at the OFDM floor (per-rung EVM margins)

**What broke.** At a true AWGN 3 dB on a peak-limited TX the receiver flipped QPSK R1/4 <-> R1/2 every
two groups for whole transfers; every R1/2 group failed and every switch aborted the frames in flight
(TNC sweep 7: 4/10 AWGN 3 dB 6 KB transfers out of time). Cause: the effective-SNR selector's single
common-mode margin, moved by whichever rung was in use, cancelled R1/2's failures with R1/4's
successes (both rungs' frames read the same EVM).

**What changed.** `EvmRateSelector` keeps one margin per rung, moved only by that rung's own groups
(`marginFor`; an unobserved rung takes the mean of the observed ones). In CLIMB mode a latent climb
the EVM window predicts to deliver less than the incumbent is held (`Connection::evmPredictedGoodput`).
A threshold re-measurement was tried and reverted (selection-biased method, see KNOWN_BUGS).

**Verification.** CTest 130/130 (EvmRateSelector 59/59 with the new `test_rung_margins_do_not_cancel`).
GUI A/B, 3 seeds x 6 cells, 4 KB, CFO 7.3 Hz, hardware TX, baseline 8902cead, mean seconds:

| cell | base | new |
|---|---|---|
| AWGN 3 dB | 238 | 199 |
| AWGN 6 dB | 63 | 63 |
| AWGN 10 dB | 55 | 55 |
| AWGN 20 dB | 44 | 44 |
| ITU Good 8 dB | 114 | 103 |
| ITU Good 20 dB | 50 | 50 |

0/36 failures; R1/4 <-> R1/2 switches at AWGN 3 dB seed 42: 10 -> 2.

## 2026-11-23 (later) — fix: a TNC that runs session after session (fading marathon)

**Harness.** New `tools/tnc_scenario.py --scenario marathon`: the same two TNC processes, never
restarted, run 5 back-to-back sessions (callers alternate, either side hangs up), each with 8 short
messages both ways, three 4.5-5 KB blocks and a closing message; every byte checked. AWGN 10 dB passed
from the start; ITU Good 10 dB seed 43 found the bugs below, one after another.

**Fixed** (details in KNOWN_BUGS):
- BUG-MCDPSK-REBUILD-DROPS-MODULATION: an MC-DPSK waveform rebuilt after the data mode lost the
  session's constellation - after a crossing back from OFDM the sender sent DQPSK labelled 16-FSK-F
  (~11 dB too weak), the receiver never decoded one and the session stuck. Encoder and decoder rebuilds
  configure the session constellation (`isMcDpskModulation`).
- BUG-TNC-UNDOES-WAVEFORM-CROSSING (P0 for the TNC on fading): `ultra_tnc` re-applied its connect-time
  waveform in its data-mode callback and undid every OFDM -> MC-DPSK follow crossing 5 ms later. The
  callback now mirrors the GUI's (profile + data mode, never the waveform).
- BUG-MFSK-LOOKAHEAD-CUT-BY-CONNECT-WAIT: the 16-FSK lookahead window was cut to a CONNECT's span.
- BUG-FILE-CHUNK-CROSSES-TRANSFERS (P0, silent data loss): late resends of a finished file transfer were
  merged into the next one. **WIRE CHANGE:** the top byte of FILE_DATA's offset and FILE_START's /
  FILE_BLOCK's size is the transfer identity; finished transfers' late frames are dropped.
- BUG-TNC-FAILED-BLOCK-SILENT: a received unit failing its CRC now ends the session (both hosts retry)
  instead of leaving a silent gap.
- BUG-TNC-STAGED-UNIT-DELETED-EARLY (P0, silent loss): the TNC deleted a staged bulk unit's file before
  its queued transfer started; the last 4 units now stay until the session ends.
- BUG-TNC-SEND-FAILURE-SILENT: a failed outbound unit or abandoned block now ends the session.
- BUG-TNC-TEMP-NAME-COLLISION (P0): same-callsign TNCs on one machine shared staged-unit file names
  (deleted/overwrote each other's units); names carry a random per-session token.
- BUG-TNC-PEER-DISCONNECTED-LATE: DISCONNECTED reaches the host when the peer's DISCONNECT arrives, not
  24 s later; a CONNECT in the re-ACK grace dials at once.
- BUG-ABORT-PEER-NOTICE-SLOW: either side, owed an exchange and hearing nothing for 3 min, declares the
  link lost (was up to ~12 min for a receiver, never for a sender).
- BUG-TNC-BUFFER-WIRE-BYTES: BUFFER counts the host's bytes (a 1-byte write: BUFFER 1), through the
  engine's message records and a TNC unit ledger (markers, compression).
- Diagnostics: the follow pick log prints the fading class input and PAPR correction (open
  BUG-FOLLOW-STAYS-MCDPSK-ON-GOOD-10DB).
- BUG-TNC-PENDING-ONLY-AT-CONNECTED closed as correct (a PING names no station).
- BUG-REDIAL-WAITS-OUT-GRACE: a CONNECT in the peer-close grace ends it (second connects 31 -> 20 s).
- BUG-SIMULTANEOUS-CONNECT-LOCKSTEP: CONNECT retries get the PING retries' random back-off.
- BUG-DISCONNECT-TIMING-NON-OFDM: the close's retry/grace/ACK-repeat derive from the control frame's
  airtime on every waveform (MC-DPSK retried over the peer's ACK on a fixed 5 s, 18/18 closes).
- BUG-DISCONNECT-LOST-IN-FADE: the last DISCONNECT retry of an OFDM session rides MC-DPSK (the peer's
  dual-listen listener decodes it 10+ dB below OFDM).
- BUG-WEAK-CHIRP-ESTABLISHES-CFO: a sub-threshold chirp no longer establishes the CFO tracker (a
  0.078-correlation false lock at -52 Hz killed a whole session).
- BUG-RESPONDER-NEVER-ASKS-TURN: an unconfirmed responder asks for the turn once a CONNECT retry interval
  passes with no duplicate CONNECT (a lost first TURNOVER deadlocked both sides); the half-open timers
  reset per session.
- BUG-LISTENER-MFSK-LOOKAHEAD-BLIND: a dual-listen listener never arms the 16-FSK look-ahead (OFDM
  chirps armed a 10.5 s blind window); proof pending the next sweep.
- BUG-MCDPSK-FAILED-SPAN-SKIP: a failed MC-DPSK decode resumes the search past its training start, not
  past the longest hypothesized frame (the listener was blind up to 10.5 s after every OFDM chirp).
- BUG-ACK-STAIRCASE-FADING-SPIKE: the tone-ACK fading column follows the median fading index of the
  recent frames (one noisy AWGN reading keyed a 6.8 s ACK past the sender's resend).
- Tried and removed: lengthening the sender's retransmission deadlines by the peer's tone-ACK length
  (GUI ITU Good 10 dB, 3 paired seeds: ~10 % slower). Open as BUG-RTO-SHORTER-THAN-PEER-ACK.
- BUG-CONNECTED-OFDM-IGNORES-CHIRP: the dual-listen MC-DPSK listener's chirp lock hints the OFDM
  primary to run its chirp+LTS detector at that position (structure-only search missed full-chirp
  control frames on fading); either decoder's MC-DPSK chirp lock hints the other, so an OFDM listener
  after a down-crossing is hinted too.
- BUG-RTO-SHORTER-THAN-PEER-ACK: the receiver caps its tone-ACK symbol duration to the longest
  staircase rung whose ACK ends before the sender's committed resend (both ends share the timing
  table); the sender-side deadline extension lost the GUI A/B and is gone.
- BUG-TNC-SIM-IGNORES-TX-MODEL: `ultra_tnc --sim-audio` honours ULTRA_SIM_PAPR_PENALTY (peak-limited TX,
  measured PAPR prior) like the GUI; TNC sweeps before this ran the average-level model.
- BUG-REPLY-ON-WRONG-WAVEFORM: a DISCONNECT ack or TURNOVER answering a frame that arrived on MC-DPSK
  rides MC-DPSK (decode results carry `decoded_mcdpsk`, reported to the protocol before delivery).
- BUG-TURN-CONTROL-LOST-AT-OFDM-FLOOR: a TURN_REQUEST retry into a peer silent for a whole retry
  interval rides MC-DPSK.
- BUG-MESSAGE-ABANDONED-ON-FOLLOW-FLAP: receiver-commanded crossings and rungs no longer spend a
  message's two-regrid allowance.
- BUG-SIMULTANEOUS-PING-LOCKSTEP: PING retries listen before talking (bounded) and the first retry
  is jittered, so two stations calling each other stop keying over each other.
- BUG-MCDPSK-CLOSE-STUCK-ON-UNPROVEN-RUNG: an unanswered MC-DPSK close steps one rung down per retry
  (retry interval recomputed for the slower rung).
- BUG-TONE-ACK-BEFORE-ARM (silent data loss): the armed tone-ACK monitor drops a detection that
  starts before the window's arm - noise in pre-arm audio was accepted as an ACK and a message reported
  delivered was never received.
- BUG-CLOSE-DURING-UNCONFIRMED-UPCROSS: a close during this end's unconfirmed up-crossing returns to
  MC-DPSK at the rung the session left (5 of 70 sweep-6 runs lost their close to it).
- Robust control copies target the peer's MC-DPSK decoder: the session's last MC-DPSK rung while this
  end's up-crossing is unconfirmed, ROBUST_MID otherwise (`Connection::robustControlModulation`, the
  robust-once callback now carries the constellation).
- BUG-ACK-STAIRCASE-NON-SNR-SOURCE: a chirp-correlation score no longer replaces the staircase's last
  in-band SNR reading (it dropped fading ACKs to the 25 ms baseline after every chirp-decoded control
  frame).

**Tests.** StreamingMCDPSK `runRebuildKeepsModulation` (fails without the fix), FileTransferController
`test_late_frames_of_a_finished_transfer_never_reach_the_next`, ConnectionAdaptive (sender link loss,
peer close, backlog bytes: 931/931), TNCBridge (3 peer-close cases), plus a regression test for
every later fix (WaveformFollow 248/248, ConnectionAdaptive 953/953, ToneBurstAckMonitor causality,
ToneAckStaircase, StreamingSignalPolicy, new OFDMControlFrames). CTest 130/130 (non-scenario).

**Verification (TNC two-station harness over OTASim, `tools/tnc_scenario.py`, 7 scenarios: short,
pingpong, bulk_then_short, reconnect, simultaneous, abort, cancel; peak-limited TX from sweep 6 on).**
- Sweep 7 (seeds 301-310, 350 runs, before the last four fixes): 343/350. Failures: 2 pre-arm false
  ACKs, 1 close on an unproven MC-DPSK rung (all since fixed, re-run PASS), 4 AWGN 3 dB 6 KB transfers
  out of time on rate flapping (BUG-LATENT-RATE-CLIMB-NO-BACKOFF, open).
- Sweep 8 (seeds 311-315, 175 runs, all fixes but the PING listen-before-talk): 174/175; the one
  failure (simultaneous, Moderate 16 dB s313) PASSes on the final build, as do 3 more simultaneous
  seeds.
- GUI gate on the final build (seed 42, CFO 7.3 Hz, hardware TX): Good 10 dB 8 KB 1090 bps PASS,
  AWGN 3 dB 2 KB 140 bps PASS (single-seed locators, not throughput claims).

## 2026-11-23 — fix: short messages and the TNC (twelve bugs found by a new two-TNC harness)

**Dead tests removed.** The 7 OTASim scenario CTests (`ota_simulator run --scenario`, behind
`ULTRA_RUN_SLOW_SCENARIO_TESTS`) could not run: their runner drove the retired SimulatedStation and was
deleted with it on 2026-05-30. Removed with their 9 JSON scenarios, the clip only they used, and the
unused `tools/ota_simulator/scenario.*` / `session_log.*`. What they covered runs on the production
stations: the new TncScenario* CTests (below), `gui_qso_scenario.sh`, and the real-radio PING captures
in CTest PingDetector. The one case nothing else covered (two stations calling each other at once) is
the new `simultaneous` scenario, and it found BUG-SIMULTANEOUS-CALL-LOCKSTEP.

**CTest.** `TncScenarioShort/Turns/Sessions/Listen` (label `slow;tnc_scenario`) run the harness on every
build (not on Windows; needs Python 3): 133/133 pass.

**Harness.** `tools/tnc_scenario.py` runs two real `ultra_tnc --sim-audio` stations over `ota_simulator
serve` and drives their command and data ports like a messaging client: short messages each way, turn
taking, simultaneous sends, a host writing in pieces, a bulk body then short replies, back-to-back
sessions, ABORT, a call nobody answers, a call to a station not listening, a cancelled call. Every check
is what the host sees, timed. The TNCSession unit suite (disabled since 2026-05-30) is back in CTest; its
in-process two-engine case was removed (it failed because of BUG-SECOND-SESSION-CONNECT-GEOMETRY below;
the harness covers it through OTASim).

**Shared modem/protocol (GUI and TNC):**
- BUG-SINGLE-FRAME-MESSAGE-UNMARKED: a one-frame payload went out without PHYSICAL_BURST_END; the
  receiver held its ACK ~11 s, past the sender's 8.75 s window, and every short message was resent.
- BUG-BINARY-FRAGMENT-OVERSIZE: binary blocks were cut to the compact DATA frame's capacity but sent in
  the smaller v2 layout and truncated; nothing between one frame and 4 KB arrived. Binary blocks now
  ride plain DATA frames like messages (their BINARY_OBJECT prefix marks them binary).
- BUG-TURN-YIELD-DEADLOCK: after yielding the first turn the initiator never asked for it back if the
  peer had nothing to say.
- BUG-TURN-REQUEST-RETRANSMIT-RACE: the TURN_REQUEST retransmit fired before the TURNOVER could arrive;
  the peer re-asserted TURNOVER over the first DATA frame of every turn.
- BUG-IRS-NEVER-NOTICES-LOST-PEER: a receiver owed data by a silent peer stayed connected forever; it
  now declares the link lost past the sender's whole retry budget.
- BUG-SECOND-SESSION-CONNECT-GEOMETRY: after an OFDM session the idle decoder sized the next CONNECT
  at the wrong constellation and never decoded it.
- BUG-DECODER-RESET-MID-DECODE: a reset from the host thread cleared the waveform under the decode
  thread (ultra_tnc SIGBUS).
- BUG-FALSE-NARROWBAND-LOCK: a wideband PONG fragment locked the idle receiver onto the narrowband chirp.

- BUG-BINARY-LOST-ON-GEOMETRY-CHANGE: a binary block in flight across a geometry change was dropped
  and the TNC host told BUFFER 0. Binary blocks now carry an object identity (`BINARY_OBJECT`
  {0x05, id}), are re-gridded like messages and de-duplicated at the receiver. **Wire change for TNC
  traffic**: a 0.6.4.x receiver would hand the 2-byte prefix to its host.

- BUG-SIMULTANEOUS-CALL-LOCKSTEP: two stations calling each other at once never connected (identical
  PING retry timers on half-duplex radios, then neither accepted the other's CONNECT, then both hosts
  claimed to be the caller). Random PING retry backoff, a CONNECT from the station being called is
  always accepted, the TNC reports the protocol's role.
- BUG-ORPHANED-DATA-TURN: a TURNOVER lost on fading left neither side with the turn and every
  TURN_REQUEST ignored; a request received without the turn now grants it (initiator wins a tie).
- BUG-MCDPSK-MESSAGE-STOP-AND-WAIT: multi-frame messages and blocks on MC-DPSK went one fragment per
  turn; they now burst like MC-DPSK file chunks.

**TNC:** BUG-TNC-ANSWERS-WHILE-NOT-LISTENING (keyed up for every PING without LISTEN ON, could accept a
call its host never saw), BUG-TNC-LISTEN-LOST-AFTER-SESSION, BUG-TNC-ABORT-NO-DISCONNECTED,
BUG-TNC-BITRATE-NOMINAL, idle STATS placeholders. Details and tests: docs/KNOWN_BUGS.md.

**Verified.** `tools/tnc_scenario.py`, AWGN 10 dB, seed 42, dial offset 7.3 Hz, `--tx-model hardware`
(seconds from the host's write; "never" = not within 240 s):

| Host-visible step | Before | After |
|---|---:|---:|
| 1-byte message, sender's BUFFER 0 | 14.3 | 5.1 |
| 250-byte message, BUFFER 0 | 13.6 | 7.4 |
| 900-byte block delivered | never | 13.8 |
| 400 bytes written in 50-byte pieces | never | 22.3 |
| first reply in the other direction | 18.8 | 10.4 |
| ping-pong turn, B to A | 18.3-19.0 | 10.0-10.1 |
| second session right after the first | never connects | 14.6 |
| ABORT: host gets DISCONNECTED | never | at once |
| non-listening station keys its transmitter | every PING | never |
| call to an absent station gives up | 210 (fake PONG) | 102 |

Whole harness on the final build (`tools/tnc_scenario.py`, 24 scenario runs): AWGN 10 dB all 11
scenarios PASS; ITU Good 8 dB (seed 43) 8/8 PASS; AWGN 0 dB on MC-DPSK 16-FSK-F (~77 bps) 5/5 PASS
(ping-pong 16-64 s a turn; before the MC-DPSK turn fix one turn hung 400 s; a 400-byte block in 50-byte
pieces 58 s, never before).

GUI (`gui_qso_scenario.sh`, AWGN 10 dB): 4 messages + reply 85 s -> 63-69 s, 2 ACK-window expiries -> 0;
AWGN 0 dB, 3 messages + reply in the script's 239 s budget: 3/3 messages delivered vs 0/3 on v0.6.4.1;
4 KB file on ITU Good 10 dB 710 bps (v0.6.4.1) vs 710-810 bps. CTest 129/129 (TNCSession re-enabled).

---

## 2026-11-23 — release: v0.6.4.1-pre-alpha

Bug-fix release on top of v0.6.4 (over-the-air compatible with 0.6.4: no frame or wire change).
Contains BUG-ARQ-RTO-SURVIVES-WAVEFORM-CROSSING (0a1d3c83) and BUG-MFSK-PHYSICAL-SNR-SCALE
(bf827180), both below. CMakeLists VERSION 0.6.4.1; README latest release + v0.6.4.1 table.
Verified: ctest 128/128 (TNCSession disabled); GUI A/B tables in the two entries below.

---

## 2026-11-23 — fix(mcdpsk): 16-FSK physical SNR on the DPSK scale (BUG-MFSK-PHYSICAL-SNR-SCALE)

**Was.** Since 16-FSK-F, a 16-FSK frame's physical SNR is measured on its payload (constant envelope
at the transmitter's peak), not its DPSK training span. It was published raw: ~6 dB above the DPSK
span's average power at the same peak, the scale every consumer was calibrated on. Its reading is
reported DPSK-equivalent (`kMfskOverDbpskReadingDb` = 6.0), the physical SNR was not. On fading the
selection SNR is the affine-corrected reading capped at physical + 2 dB, so the cap, ~6 dB high, set
the selection: the receiver commanded OFDM at ITU Good -2..-5 dB on bursts reading "physical
0.2-0.9 dB" (GUI: one or two failed OFDM excursions in nearly every Good -2 dB run, ~17-80 s each),
and at Good +2 dB the inflated selection picked OFDM QPSK R1/2, which failed and fell back.

**Now.** `updateDataSpanPhysicalSNR` publishes a 16-FSK frame's physical SNR less
`kMfskOverDbpskReadingDb`, the same scale as its reading; the 3 dB signal-presence gate stays on the
raw power. CTest DualListenEngine's fallback-physical check reads the burst scale through the constant.

**Verified.** GUI, ITU Good, 1 KB, 7.3 Hz, `--tx-model hardware`, on top of the ARQ fix (seconds;
"timer fix" = 0a1d3c83 alone, v0.6.4 from the runs above):

| SNR | seed | v0.6.4 | timer fix | + this fix |
|---|---|---|---|---|
| -5 | 42 | 414-578 | 413 | 359 |
| -5 | 44 | - | 409 | 267 |
| -2 | 42 | FAIL 1207 | 316 | 303 |
| -2 | 43 | 308 | 285 | 235 |
| -2 | 44 | 352 | 352 | 233 |
| -2 | 45 | 362 | 318 | 251 |
| 0 | 43 | 354 | 345 | 300 |
| 0 | 44 | 324 | 334 | 231 |
| +2 | 42 | 316 | 329-336 | 150 |

OFDM excursions at -5..0 dB: 9 in the timer-fix runs, 1 here (a genuine fade crest, reading -0.6).
Unchanged where no 16-FSK frame decides: AWGN 3 / 4 dB (2 KB) 123 / 113 s vs 122 / 151 s, ITU Good
5 / 8 dB (4 KB) 117 / 93 s vs 110 / 82 s with the same decisions at the same times (fading spread).
Full ctest 128/128.

## 2026-11-23 — fix(arq): a changed ACK timeout restarts the RTT estimator (BUG-ARQ-RTO-SURVIVES-WAVEFORM-CROSSING)

**Was.** `SelectiveRepeatARQ::setAckTimeout` updated the configured timeout but left the RTT
estimator, and the RTO it computes, untouched once it held a sample. On the default path the RTO floor
is the configured timeout the sample was taken under, so the estimator pinned the OLD regime's value.
After a waveform-follow excursion to OFDM and back (Connection reconfigures MC-DPSK's 45.4 s), the
sender kept OFDM's 15.57 s: on a 16-FSK-F session the 7 s tone ACK arrives ~15.7 s after the burst, so
every burst was resent ~0.1 s before its ACK, the resend went out back-to-back with the next burst and
keyed over the peer's following ACK, and every frame being a retransmission, Karn discarded every RTT
sample, so nothing corrected it. GUI (v0.6.4, ITU Good -2 dB, seed 42, 1 KB): FAIL after 1207 s, 91
retransmissions, BRAVO decoding most bursts while ALPHA heard 13 of 46 ACKs.

**Now.** A changed configured timeout (waveform crossing, MC-DPSK rung, OFDM rate) restarts the
estimator, as RFC 6298 restarts on a new path; the same value again keeps it
(`selective_repeat_arq.hpp`).

**Verified.**
- CTest SelectiveRepeatARQ `test_changed_ack_timeout_restarts_rtt_estimator`: fails on the old code
  ("changed timeout did not take effect"), passes now. Full ctest 128/128.
- GUI, ITU Good, 1 KB, 7.3 Hz, `--tx-model hardware`, fix vs v0.6.4 (seconds):

  | SNR | seed | v0.6.4 | fix |
  |---|---|---|---|
  | -2 | 42 | FAIL 1207 | 316 |
  | -2 | 43 | 308 | 285 |
  | -2 | 44 | 352 | 352 |
  | -2 | 45 | 362 | 318 |
  | -5 | 43 | 391 | 390 |
  | 0 | 43 | 354 | 345 |
  | 0 | 44 | 324 | 334 |
  | +2 | 42 | 316 | 336 |

  No case worse beyond the fading spread; the failure is gone.

## 2026-11-23 — RELEASE: v0.6.4-pre-alpha

Version 0.6.3 -> 0.6.4 in `CMakeLists.txt`. **Not compatible over the air with 0.6.3**: both stations
must upgrade. The 16-FSK handshake frame and session rungs and the moved MC-DPSK rung words (13..15 =
16-FSK, 16-FSK-F, DQPSK) are wire changes. Since v0.6.3 (36 commits):
- -10 dB links: 16-FSK handshake frame and 16-FSK rung, PING/chirp floors, SNR byte to -20 dB.
- 200 ms tone-ACK rung, and the tone-ACK candidate floor from a false-ACK budget and the span in flight.
- 16-FSK-F middle rung, replacing DBPSK: 2-2.4x faster at AWGN -10..-6 dB, 1.2-2.2x on ITU Good
  -8..0 dB.
- OFDM entry at AWGN 3-6 dB on a peak-limited transmitter: noise-corrected fading index, signed PAPR
  offset, EVM dead-rung veto.
- ARQ window-shrink ACK fix.
- CI: bounded build parallelism, the coverage flake, and the gcc/MSVC hang in ToneAckFalseAlarm.
README: v0.6.4 low-SNR results on the peak-SNR scale. Not yet measured on hardware.

## 2026-11-23 — feat(mcdpsk): 16-FSK-F middle rung (DBPSK's rate at 16-FSK's floor)

**Was.** The MC-DPSK session ladder was 16-FSK R1/4 -> DBPSK R1/4 -> DQPSK R1/4. On a peak-limited
transmitter (`--tx-model hardware`, the default) the 8-carrier DBPSK payload rides ~5 dB under its
peak while 16-FSK is constant-envelope, so DBPSK decoded worse than 16-FSK at the same rate:
`tools/lowsnr_floor` (production encoder/decoder, 7.3 Hz, 20 trials) at AWGN -10 dB 16-FSK R1/2
decodes 20/20 where DBPSK R1/4 decodes 0/20 (4/20 at -8); on ITU Good it is ahead at every SNR <= 0.

**Changed.**
- `Modulation::MFSK16_FAST` ("16FSK-F"): the 16-FSK PHY with compact session DATA frames half as long,
  the session's information block in `mcdpsk_frame::airBitsFor(cw, mod)` = roundup8(324 cw) air bits
  (turbo rate ~1/2; 3 codewords: 976 bits, 244 symbols, 5.2 s, against DBPSK's 243). Every rung
  carries the same block, so frames cut at one rung resend at another unchanged. Control frames and
  v2 chains stay full length. It replaces DBPSK as rung word 14 and `ROBUST_MID` (wire change);
  DBPSK stays the handshake control profile.
- Waveform sizing for compact frames (`MCDPSKWaveform::getCompactFrameSamplesAt` and friends) used by
  every compact-path site in the decoder; the control peek covers every rung above 16-FSK.
- Up-step margin test per rung pair (`mcDpskUpMarginDbFor`): 3 dB 16-FSK -> 16-FSK-F, 11 dB 16-FSK-F
  -> DQPSK (GUI: 16-FSK-F decodes to -10 dB, DQPSK clean only from ~0 dB; 9 and 10 dB probed DQPSK at
  -2 dB and paid a timeout each time); was 6.02 dB for every step.
- First up-probe priced for the rung the session starts at (was the bottom pair: 3 clean bursts
  instead of 2 at 16-FSK-F, one extra burst per transfer).
- Connect crossover 16-FSK / middle rung: channel -11 dB AWGN / -12 dB fading (readings -16.4 / -17.4).
- The in-session OFDM judgment carries 16-FSK readings (control scale, `kMfskOverDbpskReadingDb`) to
  the DBPSK data scale it was validated on: G(h_data) - G(h_control) on the MC-DPSK peak-control
  curve, 2.94 dB (`peak_control::mcDpskDbpskDataOverControlReadingDb`; measured 2.7-3.0). Without it
  a true AWGN 3-4 dB link stayed on 16-FSK-F until a DQPSK burst (152 vs 110 s).
- 16-FSK frames measure physical SNR on the payload (constant envelope; the training read ~6 dB low
  and failed the presence gate at 7 dB, so a fallback frame carried no up-crossing evidence).
- Fixed BUG-PAPR-LEVEL-COUNTS-MCDPSK-BURSTS and BUG-MCDPSK-LOST-FIRST-STRIDE-HANDSHAKE-PROFILE
  (KNOWN_BUGS).
- `tools/lowsnr_floor` `LOW_COMPACT=1`: the production compact frames per rung.

**Verified (GUI gate, `--tx-model hardware`, 7.3 Hz, paired vs main 2daecf08, seconds for the file;
final build except where noted).**

| case | main | 16-FSK-F |
|---|---|---|
| AWGN -10 s41 / s42 (1 KB) | 500 / 500 | **246 / 244** |
| AWGN -8 s41 / s42 (1 KB) | 587 / 632 | **247 / 246** |
| AWGN -8 s41 (2 KB) | 1010 | **421** |
| AWGN -6 s41 / s42 (1 KB) | 364 / 306 | **247 / 246** |
| AWGN -4 s41 / s42 | 218 / 373 | 231 / 375 |
| AWGN -2 s41 / s42 (2 KB) | 353 / 354 | 351 / 356 |
| AWGN -1 s43 / 0 s41 / 0 s42 / +1 s43 (2 KB) | 277 / 213 / 214 / 214 | **220** / 218 / 220 / 220 |
| AWGN -6 s44 / +2 s44 (2 KB) | 873 / 404 | **422 / 196** |
| AWGN 3 s41 / 4 s42 / 6 s41 (2 KB) | 115 / 113 / 50 | 115 / **104** / 52 |
| Good -8 s45 / -5 s41 / -5 s46 (1 KB) | 762 / 558 / 566 | **563 / 352 / 407** |
| Good -2 s42 / -2 s47 / 0 s43 / 0 s49 (1 KB) | 619 / 637 / 409 / 323 | **402 / 295 / 357 / 294** |
| Good 5 s42 / 8 s43, AWGN 20, Moderate 18 (4 KB) | 114 / 83 / 44 / 61 | 114 / 81 / 44 / 57 |

All PASS. -4 dB and below the -6 / -4 rows from the first build (9 dB margin, same low-SNR path).
2-2.4x faster from -10 to -6 dB on AWGN, 1.2-2.2x on ITU Good -8..0 dB, even elsewhere (0..+1 dB:
+2-3 %, the 16-FSK control frames of the first bursts). Fading cells are single seeds. ctest 128/128.

## 2026-11-22 — fix(ladder): OFDM entry on a peak-limited TX at AWGN 3-6 dB (fading index, PAPR offset, dead-rung veto)

**Was.** On the default `--tx-model hardware` a true AWGN 3-6 dB link stayed in MC-DPSK (~78-90 bps)
where OFDM carries 300-550. Three causes, each measured in GUI logs:
1. **BUG-MCDPSK-FADING-NOISE-INFLATED.** The MC-DPSK temporal fading index was the raw coefficient
   of variation of |x|^2; at low SNR the noise alone puts it above `kFadingAwgnMax` (0.15), so AWGN
   read as "Good" and took the 5 dB Good floor. Now noise-corrected: P = |a+n|^2 has noise variance
   2a^2 s2 + s2^2, s2 estimated per carrier from the differential residual
   (median |x_k - x_{k-1} e^{j dphi}|^2 / (2 ln 2), DBPSK/DQPSK decided phase), subtracted before the
   index (`multi_carrier_dpsk.hpp demodulateSoft`, >= 8 valid symbols).
2. **BUG-PAPR-PRIOR-STALE-PEAK-CONTROL.** The connect pick assumed OFDM rides 1.0 dB BELOW the
   MC-DPSK CONNECT (pre-peak-control prior) and clamped the measured offset to >= 0. With peak
   control ON (default since 2026-11-21) OFDM data averages ~2.9 dB ABOVE it (GUI logs: -2.9..-3.8).
   The prior is now `kPeakControlledOfdmBelowMcDpskDb = -2.9` when `peak_control::enabled()`, the
   measured offset is signed and unclamped, and both bursts are measured by their TYPICAL in-band
   level (`TxBurstNormalization::in_band_typical_rms`: median of 50 ms windows above 1e-3 x max -
   a whole-burst RMS counts the silent gaps) (`app.cpp noteTxBurstLevelForPapr`,
   `selectLadderRungPaprCorrected` now also corrects upward).
3. **BUG-LATENT-DEAD-RUNG-HOLD** (exposed by 1+2). Entering OFDM QPSK R1/4 at EVM 5 dB, the latent
   rate posterior (seeded high, one clean group) climbed to R1/2 and held it for three groups at
   0/32 codewords each while the EVM window predicted 4 % success; under `ULTRA_RATE_EVM=climb` the
   selector could only lift. Now a pick whose window frames predict p < `kDeadProb` (0.10, the
   controller's own "dead" criterion) is vetoed down to the best rung they do not rule out
   (`connection.cpp`, CLIMB branch).

**Verified (GUI gate, `--tx-model hardware`, 7.3 Hz CFO, paired vs main 2ac630ce, seconds for the file):**

| case | main | 1+2 only | 1+2+3 |
|---|---|---|---|
| AWGN 3 s41 (2 KB) | 211 | 428 | **115** |
| AWGN 4 s41 / s42 | 211 / 211 | 439 / 478 | **131 / 106** |
| AWGN 5 s41 / s42 | 211 / 211 | 186 / 197 | - |
| AWGN 6 s41 / s42 | 211 / 78 | 50 / 52 | **50** |
| AWGN 8 s41 | 74 | 53 | - |
| Good 5 s42 / 8 s43 / 12 s42 (4 KB) | 170 / 217 / 82 | 112 / 92 / 67 | **146 / 162 / 67** |
| Moderate 18 s42 | 55 | 75 | **48** |
| AWGN 20 s42 | 48 | 44 | - |
| AWGN -6 / -8 / -10, Good 0 (1-4 KB) | 409,305 / 588 / 500 / 1173 | 423,400 / 588 / 500 / 1151 | - |

All PASS. The -6 s42 and Moderate 18 differences under 1+2 were traced: identical decisions until a
lost ACK (-6) or a later rate climb (Moderate) - variance, not the change. Fading cells are single
seeds (spread is large on Good, see the 2026-11-13 feedback). ctest 128/128.

## 2026-11-22 — feat(ack): tone-ACK candidate floor from a false-ACK budget and the span in flight

**Was.** Every tone-ACK candidate had to reach 2.2x the noise-only Costas expectation
(`kCostasNoiseRatioFloor`, 2026-11-10), sized for the worst sender state. At low SNR that floor, not
the payload, limits the ACK: on the bench (`measure_ack_staircase`, AWGN) the 100 ms ACK decoded
38 % at -10 dB and 5 % at -12 at floor 2.2, against 98 % and 83 % at 1.6.

**Measured (H0).** `tools/ack_noise_h0` runs the production detector on noise only: 2.3 M windows,
the five staircase rungs, carrier search 0 and +-4.8 Hz (the connected monitor's widths). Each window
is decoded at floor 1.4 and every CRC-12-passing decode is logged with its candidate ratio and
payload. Results, with every rung scanned:
- CRC-passing noise decodes per armed hour: 19 / 5.5 / 1.2 / 0.26 / 0.081 at floors 1.5-1.9; none
  at 2.0 and above. Search 0: 14 / 4.3 / 0.99 / 0.20 / 0.023.
- The 4242 false payloads are uniform: type, epoch and group_seq are flat, and the frame_mask
  popcount is binomial(16, 1/2).
- The protocol predicate (type ACK, group_seq inside [base-1, base-1+span], frame_mask only over
  the frames still sent) therefore passes a false decode with a probability that follows from the
  field widths: ~1/64 at 16 frames in flight, ~1e-5 at 5, ~4e-7 at 1.

**Changed.** `tone_ack_false_alarm.hpp`: `toneAckNoiseRatioFloorFor(span, halfwidth, diversity)` is
the lowest floor whose accepted false-ACK rate, R(F) x P_pred(span), stays under 1e-5 per armed hour.
- R(F) = 19 exp(-12 (F - 1.5)) /h. The slope is the shallowest measured, so the floors err high.
- The result is clamped to [1.5 (lowest measured), 2.2].
- That gives 1.5 at 1-2 frames, 1.60 at 3, 1.72 at 5, 1.90 at 8, and 2.2 at 16. The rule returns
  2.36 at 16, so the old single floor is its widest-window case.
- 2.2 stays wherever the model was not measured: a carrier search wider than 5 Hz (the +-50 Hz
  acquisition case) or no diversity (narrowband band plan).
- The move-epoch echo is not counted as protection.

Plumbing:
- `Connection::armToneBurstAckListenWindow` publishes `arq_.txOutstanding()` in an atomic. The
  sender arms after every burst and the span only shrinks until the next one.
- `ProtocolEngine::toneBurstAckInFlightSpan` reads that atomic lock-free (the audio thread calls it
  every pass). It goes through `ModemEngine`/`StreamingDecoder` to
  `ToneBurstAckMonitor::setInFlightSpanProvider`, which sets `ToneBurstDetector::setNoiseRatioFloor`
  each pass.
- Without a provider (tools, standalone users) the floor stays at 2.2.

**Verified.** CTest `ToneAckFalseAlarm` checks the predicate geometry, the floor rule and budget,
the unmeasured cases and the monitor applying the provider. Full CTest 128/128. GUI A/B, paired seeds,
new build vs main (7d81f48a), `--tx-model hardware`, 7.3 Hz:
- AWGN -12 dB, 1 KB, seeds 41/42: **581/566 s vs 709/666 s** (-16 %).
- AWGN -10 dB, 3 seeds: 501/500/506 vs 501/500/501 s, identical; the ACK was not the limit there.
- ITU Good -8 dB, 1 KB, 7 seeds: mean 754 vs 723 s over 6 pairs (paired difference +31 +- 43 s, noise).
  Seed 44 failed identically in both arms (no PONG after 5 PINGs, before any ACK).
- ITU Good 0 dB, 4 KB, 2 seeds: 1049/1019 vs 900/1100 s, noise.
- AWGN 20 dB: 48 s / 1400 bps vs 48 s / 1410. ITU Good 12 dB: 83 s / 580 bps vs 83 s / 580.
- Zero fabricated or outside-window ACK drops in every run of both arms.

## 2026-11-22 — fix(arq): a window shrink no longer orphans the frames in flight (BUG-ARQ-WINDOW-SHRINK-ACK-DROP)

**Broke.** Paired GUI A/B, ITU Good 0 and 3 dB, 4 KB, seeds 64-71, `lowsnr-minus10` vs main: branch 12/16
PASS, main 15/16. All four branch failures were "max retries exceeded" mid-transfer. In each, the sender
stepped DBPSK -> 16-FSK on a silent timeout. The MC-DPSK window is timing-derived, so it shrank
3 -> 1 with seqs 22..24 in flight. The receiver decoded every 16-FSK resend and tone-ACKed "through 24",
and the sender heard every ACK, then logged `Future ACK seq=24 too far ahead of base=22, ignoring`
eight times and gave up. The far-future guard measured the ACK against the NEW window
(forward 3 > window 1 + 1). The SACK walk, the base-advance reset and both timeout loops were also
bounded by the current window, so frames past it were invisible. The bug is latent on main (any
mid-flight shrink); the 16-FSK rung (window 1) made it fire.

**Changed.** `SelectiveRepeatARQ::txSpan()` = the frames outstanding (`tx_next - tx_base`), at least the
window, at most `MAX_WINDOW`. The ACK freshness check, the SACK bitmap walk, the hole/fast-retx reset,
`timeoutRetransmitDue` and the timeout resend loop now use it. A fabricated ACK beyond the highest
sent seq is still dropped by the NEVER-SENT guard, and new sends are still capped by the window
(`getAvailableSlots`).

**Verified.** `test_arq_toneburst_fabrication` adds `test_ack_after_window_shrink_accepted` (3 in
flight, window 3 -> 1, a tone ACK through all three retires them); it fails before the fix and
6/6 pass after. ARQ/connection/tone-ACK CTests are 13/13.
A first version also widened the timeout resend loops to every outstanding frame. That made a
16-FSK resend burst 3 x 11.8 s long; the receiver (window 1) ACKed after frame 1 into the sender's own
transmission and was never heard (Good 0 dB seed 71). Resends now stay inside the current window
(60f0e1ff, `test_timeout_resend_after_shrink_is_one_window`).
GUI rerun of the branch side (Good 0 and 3 dB, 4 KB, seeds 64-71, 7.3 Hz, `--tx-model hardware`):
**16/16 PASS** (was 12/16; main 15/16). 7 runs stepped DBPSK -> 16-FSK and survived, 0 far-future drops.
Mean time: Good 0 1136 s (main 1189 s on its 7 passes), Good 3 819 s (main 872 s); within run-to-run spread.

## 2026-11-22 — feat(lowsnr): -10 dB links: 16-FSK handshake frame and session rung, PING/chirp floors

**Broke.** GUI gate, `--tx-model hardware`, AWGN, 1 KB, 7.3 Hz (2026-11-22 baseline): -4 dB PING/PONG
worked but all 10 CONNECTs failed; -6, -8 and -10 dB the responder never PONGed. Four causes:
1. *PING floor.* The PING verdict required chirp correlation >= `kPingCorrFloor` 0.30 (set 2026-06 when
   real chirps read 0.6-0.75). The detector had already accepted the dual chirp on its noise-referenced
   threshold; real chirps read ~0.28 at -6 dB and ~0.19 at -10 dB, so every PING was refused.
2. *Peak limit on the payload.* An 8-carrier DPSK payload averages 6-9 dB below its own peak; on a
   peak-limited transmitter (every real one, and the gate's default since 2026-11-21) the CONNECT's data
   rode ~7.8 dB below what a constant-envelope signal at the same PEP carries (gate level log: CONNECT
   -5.45 dB vs reference, a full-peak sine +1.29 dB). The differential detector adds ~6 dB at the per-bit
   SNRs involved: the CONNECT needed Eb/N0 ~10 dB where a coded BPSK link needs ~2.
3. *Chirp floor.* The detector kept a fixed 0.15 floor under its noise-referenced threshold (~0.11 behind
   an IF filter); at -10 dB the weaker half of a PONG's dual chirp read under 0.15 (seeds 42/43: up
   0.164-0.169), so the initiator never heard the PONG.
4. *Loss evidence below -7 dB.* A failed first frame counted as a loss only if its data section read
   above the 80 ms inter-chirp gap's noise; that reference needs a ~20 % power excess, so below ~-7 dB
   failed probes were "no frame" (GUI -8 dB: five DBPSK probe/timeout cycles of ~27 s each).
Also the SNR byte (CONNECT_ACK, MODE_CHANGE) floored at -10 dB, which was also the stale sentinel: a
real -10 dB reading was clipped and screened as "no measurement".

**Changed.**
- `streaming_frame_policy.hpp` `chirpSignatureReal`: a PING is real when the detector accepted the chirp
  (correlation > 0, implied CFO within ±50 Hz); `kPingCorrFloor` 0.30 -> 0.
- `chirp_sync.hpp` `detectChirpTemplateFFT`: the noise-referenced threshold decides wherever it can be
  measured (>= 64 cells); the fixed threshold only for windows too short to measure.
- **M-FSK in the MC-DPSK family** (`multi_carrier_dpsk.hpp`): `MultiCarrierDPSKConfig::mfsk_tones`; one
  of M tones per symbol time, continuous phase at the chirp's amplitude (constant envelope; the
  training/reference symbols scaled to that peak); `demodulateMfskSoft`: per-tone correlators at tone +
  CFO, noise from the median of the non-maximal tones, EM per-tone amplitude track (time ±12 symbols,
  ±1 tone), exact noncoherent log-I0 bit LLRs, data-aided SNR a²/s2 x Rs / 2900 Hz. Frame lengths go
  through `bitsPerSymbolTime()`.
- **M-FSK handshake frame** (`gui/modem/handshake_mfsk.hpp`, `frame_v2.hpp` `kHandshakeMfsk*`): CONNECT /
  CONNECT_ACK / CONNECT_NAK as one R1/2 codeword over 16-FSK = 162 symbols, exactly the 2-codeword DBPSK
  frame's span on the 8-carrier profile (every handshake timer holds). ModemEngine sends the first
  CONNECT of a PING cycle as DBPSK and every retry as M-FSK; a CONNECT_ACK/NAK answers in the CONNECT's
  modulation. The receiver re-demodulates a failed DBPSK CONNECT span as M-FSK
  (`MCDPSKWaveform::mfskSoftBitsOfLastFrame`); every 16-FSK reading is reported DBPSK-equivalent
  (`kMfskOverDbpskReadingDb` 6.0 dB, GUI-measured; the harness's 1.9 dB was on another scale, see below). Narrowband (4 carriers in 420 Hz) fails the orthogonality gate and keeps DBPSK.
- **16-FSK session rung** (`Modulation::MFSK16`, `connection_policy.hpp`): MC-DPSK rungs 16-FSK, DBPSK,
  DQPSK (words 13/14/15; same sps, R1/4, codewords per frame); `mcDpskBitsPerSymbolTime`,
  `mcDpskRungBelow`. `ROBUST_LOW` (a duplicate DBPSK rung) is 16-FSK R1/4 and the connect pick starts
  there below a DBPSK-equivalent reading of -12 dB (AWGN) / -6.5 dB (fading) (see below). No peak control
  on 16-FSK.
  The receiver decodes a burst's first frame in the DPSK-sized window as before; only after it fails at
  every DPSK rung does it wait for a 16-FSK frame's span (`mc_mfsk_lookahead_pending_`), so no DPSK
  frame waits longer; the peek always covers a frame at the configured rung.
- `StreamingDecoder::mcDpskBurstProvenByChirp`: in a connected MC-DPSK session a detector-accepted dual
  chirp is the peer's burst - loss evidence and 16-FSK look-ahead evidence where the energy test is blind.
- SNR byte -20..+43.75 dB (`v2::kSnrByteFloorDb`); stale sentinel -20 dB.
- Tools: `tools/mfsk_proto` (PHY feasibility), `tools/lowsnr_floor` (production encoder/decoder, peak-
  limited TX, band-limited noise like OTASim/an IF filter; `--connect`, `LOW_CLIP=1` for the data clip).

**Measured.**
- `tools/lowsnr_floor --connect` (production encoder + h = 6 control clip, 0.5 peak, AWGN, 7.3 Hz, 10
  trials), same 4.85 s airtime: DBPSK CONNECT 9/10 at -6 dB, 0/10 at -8; M-FSK 10/10 at -8 and -10,
  8/10 at -12.
- `tools/lowsnr_floor` data frames with the h = 0 clip: DBPSK R1/4 8/10 at -6, 0/10 at -8; 16-FSK R1/4
  10/10 at -10, 3/10 at -12. ITU Good: DBPSK 9/10 at 0 dB, 3-4/10 at -2..-4; 16-FSK 9/10 at -2..-4.
- GUI gate (1 KB, AWGN, 7.3 Hz, `--tx-model hardware`): -10 dB PASS seed 42 (509 s) and seed 43 (541 s),
  ~20 bps, connected on the first M-FSK retry and started at 16-FSK; -8 dB PASS (756 s, before the loss-
  evidence fix: five failed DBPSK probes); 20 dB PASS 760 bps, unchanged (connects on DBPSK, OFDM).
- ctest 127/127.

Later the same night:
- *Control clip on 16-FSK frames.* `applyControlPeakControl` ran on the M-FSK handshake frame and on 16-FSK
  session frames: nothing to clip (crest 2.28 -> 2.28 dB), but its band limit rang at the frame's
  transitions (peak 0.80 -> 0.97), so the hardware TX path scaled the payload ~1.7 dB down. Skipped for
  constant-envelope frames.
- *Fading index of an M-FSK frame.* The decoder reported the DPSK pass's index (hopping tones read as eight
  carriers fading: 0.64-1.27 on AWGN), which moved the connect pick to its fading threshold (AWGN -4 dB
  started at 16-FSK). The 16-FSK demodulator now noise-corrects its index (excess variance over
  2a^2 s2 + s2^2) and an M-FSK decode reports it: AWGN 0.00-0.09, ITU Good 0.33-0.54.
- *Tone ACK below -10 dB.* GUI AWGN -12 dB: 19 frames decoded, 19 ACKs sent at 100 ms, almost none heard.
  `tools/measure_ack_staircase` re-measured: AWGN 100 ms 95 % edge -6 dB (38 % at -10), 200 ms -10 dB;
  Good/Moderate 200 ms -4 dB. 200 ms (6.8 s ACK) is the staircase floor below the 100 ms edge + 2 dB.
  The upper rungs read 2-4 dB worse than their 2026-11-08 edges in this run (re-measure the table).

GUI after these (1 KB, 7.3 Hz): AWGN -10 dB PASS seeds 44/45 (501/562 s, reading -12.8/-13.0 before the
clip fix); AWGN -4 dB PASS 218 s 50 bps starting at DBPSK (40 bps at 16-FSK before the fading fix; the
baseline never connected); AWGN -8 dB PASS 466 s (756 s before the loss-evidence fix); ITU Good -6 dB
PASS 867 s, ITU Good -8 dB PASS 806 s; AWGN -12 dB connected, ACKs lost (before the 200 ms rung).

- *Reading scale.* GUI A/B vs main at AWGN 0 dB and ITU Good 3 dB (4 KB): the branch started at 16-FSK
  (90 vs 100 bps, 30 vs 40 bps). On the production TX path the DBPSK CONNECT reads 5.4 dB under the channel
  (-5.3/-5.4 at 0 dB, 14.2 at 20 dB; the gate's level log puts its payload 5.45 dB under the reference) and
  16-FSK ~0.6 dB over it; the harness peak-normalizes frames without the TX chain's filter and level stages
  and measured 1.9 dB. Now: 16-FSK readings less 6.0 dB; ROBUST_LOW below -12 (AWGN) / -6.5 (fading) = the
  measured crossovers (-6.5 / -1 dB channel SNR) minus the CONNECT offset.

- *Into 16-FSK on evidence only.* With 16-FSK under DBPSK, single fades on ITU Good 0/3 dB dropped DBPSK
  sessions to 16-FSK about once a minute (each excursion 2+ clean 16-FSK bursts long; 1509 / 1048 s for 4
  KB vs main's 1135 / 877). Now the receiver steps into 16-FSK only when `sessionLadderPick()` on the
  spell's readings names it (`McDpskRateController::observe` `lowest_allowed`, both the burst verdict and
  the frame-lost report; DQPSK -> DBPSK unchanged), the sender's timeout fallback into 16-FSK waits for
  its second silent timeout in a row, and the receiver arms its 16-FSK look-ahead only from its second
  failed burst start in a row (a first frame lost in a fade waited ~5 s more: 18 waits in one transfer).
- *Tone ACK and MC-DPSK readings.* With the 200 ms floor the staircase, reading MC-DPSK readings raw
  against channel-scale edges, keyed 6.8 s ACKs at AWGN -2 dB (845 vs 731 s for 4 KB, 0 retx either way);
  mapping every rung to the channel instead shortened fading ACKs to 25 ms (Good 0/3 dB: 32/10 retx). Now
  the rungs up to 100 ms are chosen from the raw reading as before, the 200 ms floor only when reading +
  `kMcDpskReadingBelowChannelDb` (5.4) is under its edge. The connect pick's 16-FSK thresholds are the
  measured channel crossovers minus the same constant.

**Final GUI state (branch `lowsnr-minus10`, 7.3 Hz, `--tx-model hardware`):** AWGN -10 dB PASS 8/8 seeds
(1 KB ~500 s, 20 bps; 4 KB 1767 s); AWGN -12 dB PASS 2/2 (549-604 s); AWGN -8 PASS; ITU Good -10 dB PASS
(1024 s); ITU Good -8 PASS 2/3 (one seed never answered a PING); ITU Good -6 PASS. Paired with main
(same seeds): AWGN 0 dB 373 / 372 s, AWGN -2 dB 735 / 731 s, AWGN 20 dB 3490 / 3490 bps, ITU Good 12 dB
1400 / 1370 bps, ITU Moderate 18 dB 1750 / 1590 bps; ITU Good 3 dB seeds 61/62/63: 1078 / 989 / 914 s vs
877 / 945 / 827 s (branch ~7 % slower, within fading's run-to-run spread, NOT resolved - seed 63 had 55 vs
14 retransmissions); ITU Good 0 dB seed 61 FAIL once on the branch at 846 s (16-FSK, 10 retries of one
frame), PASS in earlier rounds; main PASS 1135 s.

Wire change (rung words, SNR byte, the new handshake frame): not compatible with v0.6.3. Open: the h = 0
clip may give MC-DPSK DPSK data nothing (BUG-MCDPSK-PEAK-CONTROL-NO-GAIN); the tone-ACK table's upper
rungs; 16-FSK window is one 10.5 s frame per burst (the 19 s key-down target).

---

## 2026-11-21 — feat(papr): peak control for MC-DPSK control frames (h = 6 dB): the handshake connects at 0 dB peak SNR

**Broke.** On a peak-limited transmitter the CONNECT (unclipped, 9 dB crest) arrived ~8.4 dB below
the peak SNR: at 0 dB peak the PING/PONG worked but every CONNECT_ACK was lost, `Connect failed after
10 attempts` on all 3 seeds, baseline and peak control alike (GUI, `--tx-model hardware`, 7.3 Hz).

**Changed.** `ModemEngine::applyControlPeakControl` clips MC-DPSK frames sent through `transmit()`
(CONNECT, CONNECT_ACK, control frames, single frames) on the 8x1024 geometry, at h = 6 dB, not the
data bursts' 0 dB. **Why 6:** the CONNECT is also the frame the connect-time pick measures its SNR on,
and clip distortion biases the data-aided estimate it reads. `peak_control_measure --mcdpsk-snr`
(connect geometry, AWGN, clipped frame at the true SNR): data-aided reading at a true 14 dB (the
Moderate OFDM floor) 3.9 / 9.1 / 11.5 / 13.9 dB at h = 0 / 3 / 4 / 6, unbiased through 18 dB only at
h = 6; decode 50 % points (10 seeds) -3.3 unclipped, -1.8 / -2.4 / -2.8 / -3.2 dB clipped; net
handshake gain G - floor shift = +4.1 / +3.9 / +3.7 / +2.6 dB. h = the largest clip whose reading
stays unbiased through the highest connect decision threshold.

**Verified.** GUI gate, peak SNR 0 dB, 19 KB, 3 seeds: all connect on the first attempt (were 0/3)
and transfer on MC-DPSK. AWGN 25 dB 6.72 / 6.75 / 6.84 kbps (unchanged), Moderate 25 dB 2.88 / 2.75 /
2.13, Good 20 dB 2.03 / 1.99 / 2.46 (within the day's spread): the connect pick is unharmed.

---

## 2026-11-21 — RELEASE: v0.6.3-pre-alpha

Version 0.6.2 -> 0.6.3 in `CMakeLists.txt`. **Not compatible over the air with 0.6.2** (compact
OFDM and MC-DPSK data frames, the moved MC-DPSK session rung words, and peak control's rate-selector
carry, which needs the same setting on both stations): both stations must upgrade. Since v0.6.2
(105 commits): peak control on by default (4-6 dB more average power at the same PEP); 64QAM R2/3
and R3/4 rungs; TNC: no longer hears itself, recovers from a failed or abandoned session, never
leaves PTT keyed (GitHub #38); the TNC's wideband BW no longer forces OFDM; the half-duplex PONG
self-jam fix; OFDM entry floors AWGN 2.5 / Good 5 dB; the waveform follow and dual-listen work of
2026-11-11..13. The GUI gate now models a real transmitter's levels by default (`--tx-model
hardware`). README: v0.6.3 results on the peak-SNR scale. Not yet measured on hardware.

---

## 2026-11-21 — feat(rate): 64QAM R2/3 and R3/4 rungs (turbo only, cw16); MC-DPSK rung words 11/12 -> 13/14

**Why.** At AWGN 25-30 dB peak SNR the link sat on 32QAM R2/3 (3.33 bits per carrier), its top rung.
The PHY already mapped and demapped square 64QAM; it had no rung.

**Measured** (`measure_ack_fer --geometry production`, turbo, cw16, 3 seeds x 20 frames; `--mod qam64`
added): AWGN 50 % points 16QAM R2/3 9.7, 32QAM R2/3 13.3, 64QAM R2/3 14.6, 64QAM R3/4 15.9 dB (the
harness's SNR scale): 64QAM R2/3 costs 1.3 dB over our rectangular 4x8 32QAM for +20 % bits, R3/4
2.6 dB for +35 %. ITU Good: 16QAM R2/3 12.1, 64QAM R2/3 18.8, R3/4 20.0 dB, with error floors (88 % /
83 % pass at 30-32 dB). EVM thresholds by the 32QAM method (decoded frames' EVM at the 50 % point,
relative to 16QAM R2/3; the same sweep reproduces 32QAM's +3.76 exactly): +5.65 -> 17.4 dB, +6.20 ->
17.95 dB.

**What.** `kRungIdxQam64R23 = 11`, `kRungIdxQam64R34 = 12` (`kRungIdxCount` 13); ladder rows turbo-only,
Good anchors 30 / 32 (above 32QAM's 28: the CONNECT pick is unchanged below 30 dB), AWGN/Moderate
disabled like 32QAM; turbo EVM thresholds 17.4 / 17.95 (LDPC: disabled); latent thetas 24.5 / 25.7
(16QAM R2/3 + the measured Good spacing 6.7 / 7.9); the selector's constellation slots 4 -> 5; cw16 via
`recommendCWCount`; `ULTRA_FORCE_DATA_MOD=QAM64`. **Wire change:** the session rung word's MC-DPSK
values moved 11/12 -> 13/14 (still inside the 4-bit index; v0.6.3 is not 0.6.2-compatible anyway).
Peak control gives 64QAM h = 6 dB.

**Tests.** `WaveformPolicy` (Good 32 -> 64QAM R3/4, 30 -> 64QAM R2/3, 29/28 -> 32QAM R2/3),
`ConnectionPolicy` (MC-DPSK words 13/14), `EvmRateSelector` (20 dB / 18 dB QPSK frames now pick 64QAM
R3/4). Full ctest 127/127. GUI gate: pending.

---

## 2026-11-21 — test(gate): `gui_qso_scenario.sh` defaults to `--tx-model hardware`

Every burst at the same PEAK level, as a real transmitter does; `--tx-model sim` (same AVERAGE level,
the default until now) stays available. Why: no radio normalizes average power, and with peak control
on the `sim` model scores the clip's distortion with none of its power gain. Gate results before this
date are `sim` unless they say otherwise; under `hardware` the burst peak is 0.7 dB above `--snr-db`
on the PEP-over-noise-in-3-kHz scale. (`ultra_tnc`'s OTASim path still normalizes to the average
reference; the TNC gate tests are unchanged.)

---

## 2026-11-21 — feat(papr): peak control ON by default; the clipper keeps designed silence

`ULTRA_PEAK_CONTROL` defaults ON (`=0` opts out; same setting on both stations - v0.6.3 is not
compatible over the air with 0.6.2 anyway). GUI A/B, `--tx-model hardware`, 7.3 Hz, 3 seeds, peak SNR:
AWGN 20 dB 4.07-4.15 -> 5.11 kbps (+24 %), 15 dB mean +17 %, 30/25 dB even (top rung both arms);
ITU Good 20 dB 1.63 -> 2.17 kbps mean (+33 %), 12 dB 500/630 -> 1110/1210 bps (seeds 1/3);
Moderate 25 dB +17 %, 18 dB 1.20 -> 1.78 kbps (seed 3).

**Bug found by the default flip** (CTest `DualListenEngine`, "the sender's burst has its silent
inter-chirp gap"): the band limit rang into designed silence - MC-DPSK's inter-chirp gap is the
receiver's noise reference. `peak_control::apply` now restores every run of >= 1 ms of exact zeros
and leaves those runs out of the level reference. New `PeakControl` check. The AWGN 5/0 dB GUI runs
were restarted on the fixed binary.

`EvmRateSelector` runs with `ULTRA_PEAK_CONTROL=0` (its cross-constellation checks assume unclipped
frames; the clipped carry is tested in `PeakControl`). Full ctest: 127/127 with the fixes (TNCSession
disabled since 2026-05-30).

**Simulator note.** The GUI gate's default `--tx-model sim` normalizes every burst to the same AVERAGE
level, so peak control costs its clip SDR there and gains nothing; judge it (and any PHY change from
now on) with `--tx-model hardware`, which is what a real transmitter does.

---

## 2026-11-21 — fix(tnc): stop hearing itself, recover from a failed session, never leave PTT keyed (GitHub #38)

BUG-TNC-HEARS-ITSELF, BUG-TNC-STUCK-AFTER-FAILED-SESSION, BUG-TNC-PTT-STUCK-ON (KNOWN_BUGS has the
report, root causes and tests).
- `tools/ultra_tnc.cpp`: receive blanked to digital silence while keyed + PTT tail + 20 ms recovery +
  one capture buffer (hardware audio path; the GUI already mutes its receiver per transmission).
- `Connection::abort()` / `ProtocolEngine::abort()`: hard abort to DISCONNECTED in any state;
  `Connection::disconnect()` now cancels PROBING as well as CONNECTING.
- `TNCBridge::abort()` uses the hard abort (`ProtocolEnginePort::abortSession`, default = old
  behaviour for fakes); `TNCServer::evictCmdClient()` aborts the radio session when its host goes
  away or is replaced; `TNCSession::cmdDisconnect()` cancels a call in setup instead of `WRONG`.
- `TNCBridge::tick()`: TX audio that has not drained for 1 s is dropped so PTT unkeys.
- Tests: `Protocol` (+1, proven to fail without the PROBING fix), `TNCServer` (+3), `TNCBridge` (+1);
  `UltraTncSimAudio`, `TNCBridge`, `TNCServer`, `Protocol` pass.

---

## 2026-11-21 — feat(papr): peak control Phase 4 — MC-DPSK data bursts (same knob)

MC-DPSK session bursts (8 carriers 500-2500 Hz, 1024-sample symbols) carry a 9.1 dB crest.
`peak_control_measure --mcdpsk` measures the production clipper on them with distortion taken INSIDE
the tones' bands (evenly spaced tones put intermodulation on other tones): h=0 gives +5.6 dB of PEP-fair
power at a 11.9-12.4 dB tone-band SDR. The thresholds in that domain (measured in-band floors, DBPSK
R1/4 -6 dB, DQPSK +2.5 dB, moved by 10 log10(3000 / 750 Hz) = +6.02 dB) are 0.02 / 2.52 dB, so both take
h=0 for +5.3 / +5.1 dB predicted (`mcDpsk8x1024Curve`, `mcDpskToneBandThresholdDb`,
`ModemEngine::applyPeakControl` MC-DPSK branch). Other MC-DPSK profiles (narrowband 4-carrier) stay
linear. CONNECT/control frames are not clipped (they go through `transmit()`, not `transmitBurst()`).
Tests: `PeakControl` (+2 checks), `MCDPSKFrame`, `StreamingMCDPSK`, `MCDPSKClockOffset`,
`MCDPSKSnrCalibration`, `MCDPSKAckTurnaround`, `DualListenEngine*` pass.

---

## 2026-11-21 — feat(papr): peak control Phases 1+2 behind `ULTRA_PEAK_CONTROL` (default off; GUI A/B running)

**What.** (1) TX: `ModemEngine::applyPeakControl` (`modem_engine.cpp`) clips the whole key-down of a
wideband coherent OFDM data burst after `postProcessTx` (so the settling lead-in and the TX filter
cannot regrow the peak), 5 passes of envelope clip + band limit to the occupied band ± 3 carrier
spacings, at the headroom `peak_control::chooseHeadroom` derives from the rung's EVM threshold and the
Phase 0 curves (`src/ofdm/peak_control.cpp`, new, in `ultra_core`): h = 0 dB QPSK R1/4, 1 R1/2-R2/3,
2 R3/4, 3 8PSK, 4 16QAM, 5 32QAM R2/3. Live log: `Peak control QPSK R1/2: h=1 dB crest 9.55 -> 3.19 dB`.
(2) RX: the EVM rate selector stores each frame's rung and, with the knob on, carries a target rung's
threshold onto frames sent at another headroom (`thresholdOnFramesOfRungDb`, design §4.2.3).

**Why (2) is required, not a refinement.** A clipped frame's EVM cannot exceed its own distortion
floor (QPSK R1/2 at h=1: 12.85 dB). The unmodified selector compares that reading with 16QAM/32QAM
thresholds measured on unclipped frames; 32QAM R2/3's 15.5 dB is unreachable from QPSK frames at any
SNR. The carry: 16QAM R2/3's 11.75 dB becomes 10.42 dB on QPSK R1/2 frames (pinned by hand
calculation in the test).

**No receiver decode change.** The first data symbol's channel estimate comes from the comb pilots
(`channel_equalizer_pilot.cpp:689`, alpha = 1), which Phase 0 measured to share the data's Bussgang
gain to ±0.004; the LTS's different gain therefore does not reach the data decisions. (To be
confirmed by the gate.)

**Tests.** New CTest `PeakControl` (`tests/test_peak_control.cpp`): headroom monotone in the threshold,
positive gain on every rung, carry and prediction inverse to 1e-3 dB, the hand-calculated carry, and on
a production burst: crest 9.48 -> 3.11 dB, T/R silence exact zeros, out-of-band energy -42.6 dB.
`EvmRateSelector`, `Psk8Climb`, `RxAuthority`, `WaveformFollow`, `DualListenEngine*` pass. Full build
clean. GUI A/B (AWGN, peak SNR 0-30 dB, `--tx-model hardware`, 3 seeds, the reference sweep's file
sizes): pending.

---

## 2026-11-21 — measure(papr): peak-control Phase 0 — a per-rung clip is worth +3.6 to +6.4 dB on a peak-limited TX (prediction, no behaviour change)

**Why.** A peak-normalized transmitter loses the burst's crest factor in average power; coherent
OFDM bursts carry 9.8-11 dB of it. The July clipper (one 9-12 dB threshold for every rung, one pass,
no receiver model) was net −12 % on the rig and stays off. Design: `docs/PEAK_CONTROL_DESIGN_2026_11_21.md`
(per-rung headroom derived from the rung's EVM threshold and the measured clip curves, §3).

**What.** New tool `tools/peak_control_measure.cpp` (CMake target `peak_control_measure`, measurement
only): builds real bursts through `ModemEngine::transmitBurst` for all 10 wideband rungs, applies a
file-local iterative envelope clip-and-filter prototype over a headroom sweep, and measures every
data and pilot cell exactly (aligned with the encoder's genie symbol capture, correlation 1.00000
checked per symbol; aborts otherwise): crest factor, Bussgang gain (data / pilot / LTS), clip SDR,
which segment holds the peak, and the PEP-fair gain at the rung's turbo EVM threshold.

**Result** (5 passes, filter edge ± 3 carrier spacings; full table in the design doc §5a): best
headroom 0-1 dB on QPSK (+5.6 to +6.4 dB), 3-4 dB on 8PSK/16QAM (+4.1 to +5.3), 6 dB on 32QAM R2/3
(+3.6). The peak is always in the data symbols, before and after the clip. Pilots and data see the
same Bussgang gain (±0.004); the LTS does not (0.87 dB apart at h=1), so the receiver must correct an
LTS-seeded channel estimate. One pass loses 1-1.6 dB against five.

**Not yet shown:** any GUI-gate result. The prediction assumes the EVM thresholds hold with clip
noise and that pilot-estimate noise costs nothing; Phase 1 (TX clipper + RX α/LLR model behind a
lockstep knob) must prove it with `--tx-model hardware` across the matrix including clean channels.

**Verification.** `cmake --build build --target peak_control_measure && ./build/peak_control_measure --edge-bins 3`
(about 2 minutes; prints the per-rung tables and a BEST line per rung).

---

## 2026-11-14 — FIX(tnc): a wideband BW no longer forces OFDM_CHIRP; the TNC's waveform is the SNR pick, as in the GUI (BUG-TNC-BW-FORCES-OFDM)

**What broke.** Re-running the TNC's 0 dB connect check on the committed handshake fix
(`ULTRA_TNC_TEST_SNR_DB=0 ULTRA_TNC_TEST_SEED=42 build/tests/test_ultra_tnc_sim_audio
build/ota_simulator build/ultra_tnc`): the session connected (18.8 s) but in OFDM_CHIRP QPSK R1/4 at a
-1 dB reading, retransmitted 49 times and had 0 bytes acknowledged when the waveform follow crossed it
to MC-DPSK at 155 s. A GUI session at the same SNR starts in MC-DPSK.

**Root cause.** `TNCBridge::waveformForBandwidth` (since the TNC landed, 2026-05-02) mapped `BW2300`
and `BW2750` to `OFDM_CHIRP`, and `setBandwidth` set that as the engine's preferred mode. A preferred
mode is a forced waveform: `selectNegotiatedMode` returns it over the SNR pick, on the initiator
(the CONNECT carries it) and on a TNC responder alike. `ultra_tnc` calls `setBandwidth(2300)` at
startup, so every wideband TNC session was forced - below the OFDM floor (AWGN 2.5 / Good 5 dB) it ran
OFDM until the follow's patience ran out.

**What changed.** `src/tnc/tnc_bridge.cpp`: a wideband BW maps to `WaveformMode::AUTO` (BWxxx picks
the occupied bandwidth, not a waveform; 500 Hz still selects OFDM_NARROW, its only family). The
BITRATE line posted at CONNECTED keeps the bandwidth's nominal OFDM rate through the new
`nominalBitrateForBandwidth` (2208 / 386 bps, unchanged on the wire to the host): it is posted from the
connection callback, which runs under the engine's mutex, so it cannot read the negotiated mode.
`tests/test_tnc_bridge.cpp`: BW2300 and BW2750 after BW500 leave the engine AUTO (the old tests
asserted the forcing). Docs: TNC_INTERFACE.md bandwidth mapping, MODEM_INFRASTRUCTURE_MAP.md §4.

**Verification.** `TNCBridge` 23/23; `UltraTncSimAudio` (AWGN 15 dB, 8 KB) passes in 56.3 s (56.1-58.3 s
in earlier runs - OFDM picked as before); the 0 dB run above now connects in MC-DPSK (18.8 s), 0
retransmissions, ~3 KB acknowledged by 250 s against 0 B before (the 8 KB payload still outlasts the
test's 240 s data window at 0 dB, as before). Full ctest green.

## 2026-11-14 — VERIFY: the committed handshake fix (041dae4f) re-run on the exact build

The 2026-11-13 verification binary was built while the follow goodput rule (later stashed) was still
in the tree; the rule fired in one of its 30 runs (`pr_good0_s63`). Re-run on the build of b65ae3f9
(GUI gate, `--cfo-hz 7.3`, 3 trees): realistic radio Good 5 dB seed 65 (never connected before the fix)
PASS 553 s; Good -3 dB seed 65 (never connected before) PASS 235 s; Good 0 dB seed 63 PASS 311 s; fade
PASS 215 s; Moderate 15 PASS 133 s; narrowband Good 22 PASS 147 s; AWGN 10 PASS 84 s; Good 20 PASS 68 s
(3800 bps); AWGN 3 PASS 57 s. 9/9, times inside the earlier campaign's spread.

## 2026-11-13 — INVESTIGATION(follow): the 0-1 dB "flapping" on ITU Good is run-to-run spread, not a defect (BUG-FOLLOW-CLIMB-NO-HYSTERESIS closed)

**Claim under test.** 2026-11-12: at a true 0-1 dB on ITU Good the waveform follow climbs to OFDM on one
high reading and the failed climbs cost time (Good 1 dB 415 vs 340 s, Good 0 dB 322 vs 244 s).

**What the data says.** Those were single-seed pairs, and the GUI gate's run-to-run spread at 0-1 dB
fading is larger: the same effective code ran Good 0 dB seed 62 in 245 and 616 s, seed 64 in 481 and
267 s (AWGN repeats within +/-2 s; awgn2 211-214 s in ten runs). In the five-seed campaign the time at
0-1 dB went into OFDM spells that delivered about MC-DPSK's floor rate (~3-6 B/s against DBPSK's
3.6 B/s model), not into the climbs: OFDM and MC-DPSK carry about the same there.

**What was tried.** A receiver rule commanding MC-DPSK when an OFDM spell's realized goodput trails
MC-DPSK's (judged after two OFDM rounds, short by more than one frame; MC-DPSK's rate measured from
the session's MC-DPSK spells, else the DBPSK model), counting the climb failed even if it had held.
GUI A/B against the same build without it: Good 0/1/2/3/5 dB and AWGN 2 dB x seeds 61-65, five moving
channels x 2 seeds - 37/37 pass in both arms, the rule never fired, 22/37 pairs faster (p = 0.32).
Not shipped (`git stash`: "follow goodput down-rule"): no measured effect, and a receiver whose sender
pauses mid-object would read the pause as a trickle. It stays available for a link where OFDM does
trickle below MC-DPSK (interference the simulator does not model).

**Method note.** At 0-1 dB fading compare >= 5 seeds per arm, and grep for the new mechanism's own log
line before crediting it - here the early pairs "won" 493/664 and 245/616 s with the rule never firing.

---

## 2026-11-13 — FIX(handshake): once a CONNECT can be on the air, a responder decodes it whole before calling it a PING (BUG-PONG-JAMS-WEAK-CONNECT)

**What broke.** Multi-seed GUI campaign (5 new seeds x 30 scenarios): the realistic-radio scenario
(`--tx-model hardware --tx-pa on --clock-ppm 50`, ITU Good 5 dB, about -4.5 dB in-band at the
receiver) never connected on seed 65, and the verification batch found the same on plain ITU Good
-3 dB, seed 65. In both, the first CONNECT failed to decode - normal at that SNR - and every retry
after it was destroyed by the responder itself: it called the CONNECT a PING about 3.4 s into the
4.8 s frame and keyed its PONG over the last 1.6 s (realistic radio, retry 2: CONNECT on the air
34.85-39.9 s, PONG keyed at 38.24 s). A half-duplex radio hears nothing while keyed, and the
CONNECT's two codewords are interleaved over the whole frame. The TNC was worse: at AWGN 0 dB it never
connected - it PONGed over the very first CONNECT (`test_ultra_tnc_sim_audio`, `ULTRA_TNC_TEST_SNR_DB=0`).

**Root cause.** While a bare chirp is plausible (`bare_chirp_expected_`), two sites skipped the fixed
CONNECT decode when the post-training gap read as noise (`gap_is_noise`: in-band RMS within
`kPingNoiseGapFactor` = 1.5 of the noise reference) - the CW0-peek wait decision and the pre-LDPC robust
PING emit. 1.5 in RMS is 2.25 in power: every payload under about +1 dB in-band reads as noise, above
the MC-DPSK CONNECT's decode floor (-6 dB AWGN, about -3 dB Good). The GUI clears
`bare_chirp_expected_` for 20 s after its PONG; the initiator retries every 20.2 s and the verdict lands
~3.4 s into the frame, so the window closed just before every retry's verdict. The TNC never sets the
flag, so there the arm was always on, the first CONNECT included. The comment that called a PONG over
a CONNECT a no-op (the initiator is transmitting) dated from the full-duplex simulator (until
2026-11-11).

**What changed.** `streaming_frame_policy.hpp`: `PingFrameDecision` carries the training's in-band RMS -
the FIR pass that primes the gap filter already computed it and discarded it - and
`gap_test_informative`: the training clears the gap gate by `kPingGapInformativeMarginDb` = 3 dB (three
spreads of the three 2BT power estimates ~1.1 dB + ~2 dB for the fade moving between training and gap),
so a payload up to 3 dB under the training's level still reads above it.
`payloadAbsenceProvenBeforeDecode()` = a silent gap, or a noise-level gap where a payload would have
shown; `pingVerdictBeforeDecodeAllowed(decision, connect_plausible)` asks for that proof only once a
CONNECT can be on the air. An initiator sends CONNECT only after a PONG, so `StreamingDecoder` marks a
CONNECT plausible when it emits a PING while disconnected (`connect_frame_plausible_`, cleared on every
session-state change in `setMode`): first contact keeps the immediate PONG, the CONNECT and its retries
are decoded whole first. Both pre-decode sites use it (`streaming_ofdm_decode.cpp`); PATH2 after the
full decode keeps the plain gap verdict, so a payload-free frame is still a PING - its PONG now leaves
after the frame did. The PATH2 logs print the training's in-band RMS and the verdict. Shared decoder:
GUI, TNC and CLI alike. INV-HALF-DUPLEX-REPLY-001.

**Cost.** A PING heard after this end has already PONGed (a re-PING after a lost PONG), with its
training under ~5.4 dB in-band, is answered after the fixed-CONNECT span (~1.7-3.4 s later); the
initiator's MC-DPSK PING timeout is 20 s (`ROBUST_LOW_PING_TIMEOUT_MS`). A first version that decoded
every such PING first cost every low-SNR connect ~4 s (GUI AWGN -3..3 dB: 21 s against 17 s).

**Verification.** CTest `StreamingFramePolicy` (new `test_weak_connect_is_not_a_ping_before_decode`: a
CONNECT at -6.8 dB in-band proves nothing before the decode once a CONNECT is plausible, is answered at
once at first contact, and is still a PING after the decode; a strong PING is answered at once; the 3 dB
boundary; a payload 3 dB under an informative training is still seen; no noise reference, no verdict);
full ctest 126/126. TNC at AWGN 0 dB: never connected before, 19.1 s now (22.5 s with the decode-every-
PING first version). GUI, same scenarios and seeds, against the build before and the decode-every-PING first version:

| Low-SNR handshake | This fix | First version | Build before |
|---|---|---|---|
| Realistic radio, ITU Good 5 dB, 2 KB, seeds 61-70 | 10/10; connect median 17 s; 6 CONNECT retries; 0 CONNECTs read as PINGs | 10/10; 43 s; 11; 2 | 9/10 (s65 never connected); 41 s; 24; 13 |
| ITU Good -3 dB, 1 KB, seeds 61-65 | 5/5; 41 s; 5; 1 | 5/5; 65 s; 8; 1 | 4/5 (s65 never connected); 51 s; 16; 8 |
| ITU Good 0 dB, 1 KB, seeds 61-65 | 5/5; 17 s; 0 | 5/5; 41 s; 4 | 5/5; 17 s; 1 |
| AWGN 0 and -3 dB, 1 KB, seeds 61-65 | 10/10; 17 s | 10/10; 21 s | 10/10; 17 s |

30/30 handshakes against 28/30; transfer times otherwise inside the seed-to-seed spread (17/24 pairs
faster than the build before). The regression set on the first version (AWGN 1/3/10 dB, ITU Good
1/5/10/20 dB, Poor 15 dB, narrowband AWGN/Good 22 dB and behind a 500 Hz filter, 2 seeds each) was
unchanged; this fix decides those exactly as before (their PINGs are silent or informative).

---

## 2026-11-12 — TUNE(policy): AWGN OFDM entry floor 4 -> 2.5 dB under ULTRA_FAST - the link chase-combines its resends

**What changed and why.** The 4 dB floor of the previous entry was QPSK R1/4's single-frame 10 %-FER
point. That is the wrong reference for an ARQ link whose resends are chase-combined: `measure_ack_fer`
(single shot, production geometry, 7.3 Hz) reads QPSK R1/4 at 42 % FER and R1/2 at 100 % at 3 dB, while
the GUI session at a true AWGN 3 dB - MC-DPSK readings 2.5-2.8 dB, the OFDM receiver's own LTS estimate
2.9 dB, so the scale is the same - ran QPSK R1/2 at 550-620 bps. `kOFDMEntryFloorAwgnMeasuredDb` = 2.5.
The PAPR-correction test now uses a 6 dB peak cost so that OFDM is ruled out under every profile's floor.

**Verification.** ctest 126/126 on this commit's tree. GUI (two `ultra_gui -sim` stations over OTASim,
AWGN, `--cfo-hz 7.3`, 2 KB), floor 2.5 against the MC-DPSK sessions of the 4/6 A/B at the same SNRs: a
true 3 dB, seeds 44-46 - 54/57/57 s on OFDM from the start against 207-209 s; 2 dB, seed 44 climbed to
OFDM during the session and finished in 164 s against 208 s, seed 45 stayed on MC-DPSK (209 s); 1 dB,
seed 44 stayed (208 s); 6/6 PASS.

---

## 2026-11-12 — TUNE(policy): AWGN OFDM entry floor 6 -> 4 dB under ULTRA_FAST, measured; the MC-DPSK sub-ladder has its own floors

**What changed and why.** The 6 dB AWGN floor (2026-11-09) was QPSK R1/4's measured 10 %-FER point
(4.0 dB) plus 2 dB "for the connect estimate and for the control plane, which is weaker than the data
rung at the edge", after one AWGN@5 run lost every ACK to BUG-ASYNC-ACK-ALWAYS-DROPPED. That bug is
fixed and the edge control plane now decodes every acquired descriptor with its 82 fixed bits pinned
(~2 dB, INV-DESC-KNOWN-001); the AWGN selection SNR is accurate (no fading bias), so the floor is now
the data rung's own point: `kOFDMEntryFloorAwgnMeasuredDb` = 4 under `ULTRA_FAST` (`ULTRA_FAST=0` keeps
8). The MC-DPSK rungs below the OFDM floor move to `mcDpskLadderRung(snr, class, ofdm_floor)`;
`selectLadderRung` is unchanged in effect, and the PAPR-corrected pick (OFDM ruled out on a
peak-limited TX at an SNR above its floor) now evaluates the MC-DPSK rungs at the measured SNR on their
own floors - capping the reading just under the OFDM floor picked the deepest DBPSK fallback for a
measured 5 dB once that floor sat at 4. The ladder boundary tests check the shape for whichever floor
is active (OFDM at the floor, MC-DPSK just under it, monotone, DQPSK never under DBPSK-mid); the
spell-class follow test places its returned frame just under the active AWGN floor.

**Verification.** ctest 126/126 on this commit's tree. GUI A/B (two `ultra_gui -sim` stations over
OTASim, one build, floor 4 in one checkout and the old 6 in the other, run side by side; AWGN,
`--cfo-hz 7.3`): a true 4 dB, 4 KB, seeds 44-46 - 107/87/85 s against 367/366/366 s; 5 dB, seeds 44-45 -
60/61 s against 366/368 s (OFDM QPSK R1/2 at 420-1030 bps where MC-DPSK delivered 100); 3 dB seeds
44-45 and 2 dB seed 44, 2 KB - 207/208/208 s against 207/209/209 s (the reading stays under 4, both
stay on MC-DPSK, no crossing); 16/16 PASS. Below a true 2 dB unchanged by construction.

---

## 2026-11-12 — FIX(sync): the chirp detector's threshold is referenced to the noise in the chirp's band (BUG-NB-CHIRP-FALSE-LOCK-FILTERED)

**What broke.** `ChirpSync::detectDualChirp` accepted a normalized matched-filter correlation >= 0.15,
a fixed number. A ratio, but its distribution under noise is not fixed: it is set by how much of the
noise lies inside the template's band. White noise over the 24 kHz stream leaves the 500 Hz narrowband
chirp's noise maxima near 0.03; behind a radio's 500 Hz IF filter all of the noise is in that band and
the maxima rise to 0.16-0.21 - GUI narrowband behind `--rx-filter 1250-1750`: 16-21 false "anchors" per
station per 4 KB transfer against 0.99 for every real one (the sending station's false locks were what
BUG-SENDER-BACKSTOP-STEALS-ACK turned into a failed transfer).

**What changed.** `detectChirpTemplateFFT` measures the noise in the window it searches: the lags,
sampled once per quarter of the template's coherence length (1 / bandwidth), give the Rayleigh scale
from their median (median = s sqrt(2 ln 2), robust to the few lags a real chirp occupies); a peak must
clear s sqrt(2 ln N), N = one correlation cell per 1 / bandwidth over an hour of audio - one false lock
per hour of noise. The fixed 0.15 stays as the floor: the noise-referenced level is 0.035-0.037 in white
noise and ~0.11 for the wideband chirp behind an SSB filter, so it decides only behind a narrow filter
(0.24 for the narrowband chirp there). A refused peak above the fixed threshold is logged (1st, then
every 100th). The time-domain fallback for short buffers keeps the fixed threshold.

**Verification.** ctest 126/126 on this commit's tree; new CTest `ChirpCfar`: noise filtered to the
narrowband chirp's band gave 13 false locks in 30 search windows at the fixed threshold and 0 with the
floor; real narrowband chirps at 0 and -6 dB in-band 6/6 found; in white noise the floor reads
0.035-0.037 and nothing locks; the wideband chirp at -4 dB in-band 6/6 found. GUI (two `ultra_gui -sim`
stations over OTASim), 8/8 PASS: narrowband behind the 500 Hz filter AWGN 20 / Good 20 dB 124 / 110 s
with no false anchor at either station (the run before: 2-3; the original failing run: 20) and all 5
real ones found; narrowband AWGN 22 dB 140 s; ITU Good 20 dB 92 s, AWGN 20 dB 66 s, ITU Good 5 dB
124 s, MC-DPSK AWGN -3 dB 136 s and ITU Good 0 dB 322 s - the floor refused no peak in any of these
(their times are their earlier runs' within scatter; the Good 0 dB session lost time to an OFDM
up-crossing that failed, see the next entry).

---

## 2026-11-12 — TUNE(policy): ITU Good OFDM entry floor 8 -> 5 dB under ULTRA_FAST, measured

**What changed and why.** The connect pick and the waveform-follow pick compare a selection SNR with a
per-class OFDM entry floor; on ITU Good it was 8 dB (2026-07-07 `measure_ack_fer` sweep, LDPC frames).
At a true 5 dB ITU Good that selection SNR reads 4.5/5.2/6.6/7.8/8.8 dB (p10..p90, 277 follow picks),
so most marginal sessions started on MC-DPSK and spent 150-370 s there before the follow climbed - while
OFDM QPSK R1/2 now holds at a true 1-5 dB (turbo data frames, compact frames, the descriptor fixes of
this evening). `ofdmEntryFloorGoodDb()` returns 5 dB under `ULTRA_FAST` (`kOFDMEntryFloorGoodMeasuredDb`),
8 dB with `ULTRA_FAST=0` (the rig A/B baseline arm); `ULTRA_OFDM_FLOOR_GOOD_DB` overrides. The QPSK
R1/4 ladder anchor keeps the old constant (below the lowest anchor the OFDM pick is R1/4 anyway, as
for AWGN). The MC-DPSK DQPSK floor under it - `min(DBPSK-mid + 1, OFDM floor - 0.5)` - would have
fallen to 4.5 dB, below the DBPSK-mid floor it is a margin over; it is now bounded by that floor, so
on Good the sub-band below 5 dB is DBPSK (no change where the floors leave room: AWGN 5.5, Good 7 at
the 8 dB floor). Boundary tests follow the active floor; the Good ladder test checks monotonicity and
that DQPSK is never picked under DBPSK-mid.

**Verification.** ctest 125/125 on this commit's tree. GUI A/B (two `ultra_gui -sim` stations over
OTASim, one build, floor 5 in one checkout and the old 8 in the other, run side by side; ITU Good,
`--cfo-hz 7.3`): true 5 dB, 8 KB, seeds 44-49 - 879 s against 992 s (-11 %); 3 dB, 8 KB, seeds 44-46 -
789 against 1325 s (-40 %); 2 dB, 4 KB, seeds 44-45 - 375 against 1255 s; 1 dB, 2 KB, seeds 44-46 - 809
against 1060 s; 32/32 PASS. Every gain is a session that floor 5 starts on OFDM (seed 49 at 5 dB 157 vs
285 s; 3 dB seed 45 143 vs 519 s; 2 dB seed 45 145 vs 661 s); where both floors start the same way the
times agree within scatter. One loss: a 1 dB seed whose follow crossed five times (415 against 340 s).
Below 1 dB not measured; the follow still falls back to MC-DPSK after 60 s without progress. Those
runs predate the DQPSK bound, which none of them reached (every MC-DPSK start was DBPSK).

---

## 2026-11-12 — FIX(ack): the station holding the DATA turn ignores the anchored-burst backstop (BUG-SENDER-BACKSTOP-STEALS-ACK)

**What broke.** The anchored-burst backstop (`Connection::noteAnchoredBurstNoGroup`: "an anchor framed
no group") is receiver machinery - a re-confirm ACK, a crater verdict, follow evidence. It also ran at
the station holding the DATA turn, where the peer originates no group and every such event is a false
chirp lock. GUI narrowband behind a 500 Hz IF filter (`--rx-filter 1250-1750`, AWGN 20 dB, 4 KB): the
sending station took 20 false locks (normalized correlation 0.16-0.21 against 0.99 for real anchors;
the IF filter puts all the noise in the chirp's band, where the fixed 0.15 threshold sits inside the
noise maxima) and keyed 15 re-confirms, each queued behind its own burst and so on the air exactly
when the receiver ACKed that burst. Half-duplex, the sender heard none of them while the receiver
decoded every group 4/4: FAIL at 361 s (measured at 340 bps on 2026-11-10, before OTASim modelled
half-duplex stations). The same sender-side backstop fired once or twice in 4 of 694 other GUI runs.

**What changed.** The handler returns while `local_data_turn_` (one ISS at a time: the peer cannot be
sending a group). The receiver-side backstop tests now build the receiver as the non-ISS it is
(`makePeerIss`). Open: the narrowband chirp threshold is not referenced to the in-band noise
(BUG-NB-CHIRP-FALSE-LOCK-FILTERED).

**Verification.** ctest 125/125 on this commit's tree; ConnectionAdaptive
`test_anchored_backstop_ignored_while_holding_the_data_turn` fails without the guard. GUI (two
`ultra_gui -sim` stations over OTASim): narrowband behind the 500 Hz filter, AWGN 20 dB seeds 44 and
45 and ITU Good 20 dB seed 44 - PASS in 123, 123 and 110 s (370-440 bps; the same case FAILED at 361 s
the hour before); narrowband AWGN 22 dB 139 s, ITU Good 20 -> 5 dB drop seed 47 289 s, ITU Good 20 dB
93 s - as before.

---

## 2026-11-12 — FIX(rate): a verdict with no evidence keeps the receiver's last command (BUG-UNPROVEN-HOLD-REVERSES-STEPDOWN)

**What broke.** The receiver's latent rate path answers a group whose geometry is unproven (the
anchored-burst backstop's re-confirm; a group whose descriptor and members both died) with a "hold".
It held the physical rung - the one the receiver last saw announced. After a step-down whose
descriptor it lost, that is the old rung: GUI ITU Good 20 -> 5 dB drop, seed 44, idx 2 commanded and
obeyed, the QPSK R1/2 group's descriptor lost, and the backstop's verdict re-commanded idx 3, the rung
that had just failed (9 unproven holds in 45 GUI runs at 5 dB; 5 changed the previous command, 4 up).

**What changed.** `Connection::updateRxAuthorityCommand`: with no proven geometry the command is the
one this end issued last (`rx_authority_cmd_`, when it names an enabled rung); the physical rung only
when it has issued none. No new evidence, no new decision - and the standing decision keeps riding
the ACKs (ACK diversity for a command the sender may not have heard).

**Verification.** ctest 125/125 on this commit's tree; ConnectionAdaptive
`test_latent_unproven_verdict_keeps_the_last_command` fails without the change (idx 3 where idx 2
was commanded). GUI regression set with it (13 cases): ITU Good 20 dB 92/75 s, AWGN 20/25 dB 65/79 s,
fade 219 s, QSB 225 s, 60 s outage 180 s, 0 -> 20 dB step-up 101 s, Moderate fade 226 s, AWGN ramp
91 s, narrowband AWGN 22 / Good 22 139/139 s - each within a few seconds of its earlier run; the 13th,
narrowband behind a 500 Hz filter, failed on BUG-SENDER-BACKSTOP-STEALS-ACK (fixed in this commit).

---

## 2026-11-12 — FIX(arq): every burst descriptor names the sender's window; the receiver anchors to it (BUG-STEPDOWN-ANSWER-DISCARDED, BUG-ERA-HEAD-LOST-SILENCE)

**What broke.** A rate change that re-cuts the sender's ARQ window starts a new move epoch, and the
sender ignores any ACK of another era. The receiver learned the era only from a decoded DATA frame.
GUI, ITU Good, 20 -> 5 dB drop (12 drop runs over the g9/g10/g12 batches):
- seed 44 (all three batches) and seed 45 (g10): the first group at the stepped-down rung failed
  entirely; the receiver's answer - "nothing decoded, go to QPSK R1/2" - was in the old era and the
  sender rejected it before commit, 3-6 times. With the receiver as rate authority the sender held the
  failing rung for 4 rounds until the follow left OFDM at its 60 s patience (39.6-40.0 s -> 102.5-103.0 s).
- seed 45 (g9, g12): the group's era-head frame failed while frames 2-4 decoded; the receiver adopted
  the era unanchored and suppressed every ACK - six silent rounds, follow crossing at 92-93 s.

**What changed.** `protocol/descriptor_window_anchor.hpp` (INV-DESC-WINDOW-001): the BURST_HEADER
header seq field (always 0 on the unified-seq path) carries `present | move epoch | tx base mod 8192`.
`Connection::burstWindowAnchorWord()` stamps it at both burst sends (through the existing group_seq
argument, so the GUI, TNC and test frontends pass it unchanged). The decoder unpacks it at descriptor
consume and fires `BurstWindowAnchorCallback` before the group's frames (from every decoder - one ARQ
per session); `ProtocolEngine/Connection::noteBurstWindowAnchor` -> `SelectiveRepeatARQ::
adoptPeerWindowAnchor` adopts the era (old-era slots discarded, FILE payloads delivered first) and
sets `rx_base` to the sender's base, unless already anchored in that era. A base more than one
window behind the receiver's next-expected seq, or more than one window per era change ahead of it,
is refused (the sender's cannot be there: a switch's abort abandons the frames in flight and moves
the base past them - in the seed-44 drop the new base was 9 while the receiver waited for 5). Safety is the EPOCH_REBASE argument: a cumulative claim below the sender's tx base names only
retired seqs. The known-bit decode (INV-DESC-KNOWN-001) is unaffected (the seq bytes are not pinned).
`ULTRA_DESCRIPTOR_WINDOW_ANCHOR=0` turns both halves off.

**Verification.** ctest 125/125 on this commit's tree (`DescriptorWindowAnchor` new: the word codec,
the known bits, the decoder handing the anchor over end to end, and at the ARQ both failures reproduced
and fixed, including the switch's own abandon path; 14 checks fail with the adoption disabled). GUI A/B
(two `ultra_gui -sim` stations over OTASim, this tree against the previous commit in a second checkout,
run side by side): ITU Good 20 -> 5 dB drop, 16 KB, seeds 44-47 - 919 s against 1228 s (-25 %:
229/332, 195/236, 209/265, 286/395 s), every seed faster; the anchor was adopted 1-2 times per run and
the receiver never went unanchored (control: 1-3 suppressed groups in seeds 45-47, 4 old-era answers
rejected in seed 44); seeds 44-46 stayed on OFDM where the control crossed to MC-DPSK and back in 44
and 47. ITU Good 5 dB, 8 KB, seeds 44-49: 1063 s against 1161 s - no era change in these runs, the
difference is the MC-DPSK -> OFDM crossing time. 20/20 PASS. The first version refused a sender base
ahead of the receiver's; the GUI showed the refusal (base 9 against 5) and the span was corrected
before these runs.

---

## 2026-11-12 — FIX(ack): one tone-ACK staircase for GUI and TNC, fast to lengthen (BUG-ACK-STAIRCASE-SLOW-ON-DROP, BUG-TNC-ACK-FIXED-25MS, BUG-MCDPSK-ACK-STAIRCASE-BYPASSED)

**What broke.**
- The GUI's ACK symbol duration read the median of the last 5 frame SNRs (ULTRA_ACK_SNR_MEDIAN,
  against a single trough snapshot lengthening the ACK). After a real drop the median held the
  pre-drop reading for three frames: GUI ITU Good 20 -> 5 dB (drop seeds 44/45, both g9 and g10
  batches) - 12 ms ACKs (`snr_used=12.0`) sent while the latest readings were 0.3-6.9 dB, below the
  12 ms ACK's 95 % edge on fading (6-8 dB); the sender heard none, and with no ACK it held QPSK R2/3
  for 4 silent rounds (70 s) until the follow fell back.
- The headless TNC passed no duration: every ACK went out at the 25 ms baseline whatever the channel.
- An MC-DPSK session's readings (MCDPSK_IN_BAND) were not trusted, so its ACKs were always 25 ms,
  whose 95 % edge on fading is +2..+4 dB - far above where MC-DPSK runs.

**What changed.** `gui/modem/tone_ack_staircase.hpp` `ToneAckStaircase` (INV-TONE-ACK-006), fed by the
shared binding's `after_rx_data` hook and read on the ACK callback by both `app.cpp` and
`tools/ultra_tnc.cpp`: reading = min(median of 5, latest) - fast to lengthen, slow to shorten (a lost
ACK costs the sender's whole round, 8-17 s; a needlessly long one at most ~3 s of air); an OFDM/idle
source picks the rung (fading column when the frames measured fading); an MC-DPSK reading may lengthen
the ACK past the baseline, never shorten it, read in the AWGN column - it is the data-aided estimate,
which already carries the fade loss (a 5 dB ITU Good channel reads 0.6-2.3 dB); the fading column made
every MC-DPSK ACK there 100 ms (3.4 s, +2.5 s a round) although all 25 ms ones had been heard (16/16);
any other source: the baseline.

**Verification.** ctest 124/124 on this commit's tree (`ToneAckStaircase` new). GUI (two `ultra_gui -sim` stations over OTASim), the ITU Good 5 dB marginal set with this staircase but MC-DPSK readings on the fading column: 8/8 PASS, 113-389 s, 1657 s in all (the 7 runs comparable with the two earlier batches 1317 s against 1395 and 1249 s - inside this zone's scatter); after the 20 -> 5 dB drop the receiver's ACK lengthened 12 -> 25 -> 50 -> 100 ms as its readings fell 14 -> 7 -> 5.1 -> 2.0 dB (before: 12 ms for three ACKs). With the AWGN column for MC-DPSK readings (this commit): Good 5 dB seeds 49 and 48 374 and 130 s, Good 0 dB 1 KB 244 s, AWGN -3 dB 1 KB 143 s, a 20 -> 0 dB drop held for a whole 4 KB transfer 875 s - all PASS, and MC-DPSK spells at Good 5 dB ACK at 25 ms.

---

## 2026-11-12 — FIX(follow): an MC-DPSK receiver hears its peer's fallback geometry (BUG-MCDPSK-FALLBACK-GEOMETRY-UNHEARD)

**What broke (session death).** A session that connected on MC-DPSK Robust (DQPSK, 4 codewords per
frame) commanded an up-crossing; the sender's first OFDM burst was lost (its descriptor read |llr| 0.37)
and the sender, with no ACK for it, fell back to the follow's down target, ROBUST_MID (DBPSK, 3
codewords). The receiver had decoded nothing of the OFDM burst, so it never flipped and kept
listening at the session's 4 codewords: every compact first frame failed at both constellations, and
13 resends - chirps at 20-22 dB sync quality - went unheard until the ARQ gave up (GUI ITU Good 5 dB,
seed 49, FAIL at 582 s). The receiver's other path to the fallback (a flipped MC-DPSK listener,
BUG-LISTENER-KEEPS-SESSION-PROFILE) needs the OFDM burst decoded first.

**What changed.**
- `StreamingDecoder::decodeMcDpskCompactFirstFrame` tries a connected first frame at every MC-DPSK
  ladder geometry (`mcDpskCompactCodewordHypotheses`: the session's frame size first, then ROBUST_MID's
  and Robust's) at every constellation; the first-frame look-ahead covers the longest. A frame at
  another size sets the burst's frame size and is reported before delivery
  (`setMcDpskGeometryCallback` -> `ModemEngine` (primary only) -> `ProtocolEngine` ->
  `Connection::noteRxMcDpskGeometry`).
- `Connection::noteRxMcDpskGeometry`: at the down-target geometry the receiver follows the peer
  (`applyWaveformCrossing` now also re-profiles an MC-DPSK session not at ROBUST_MID), and an
  up-crossing it commanded counts as failed (the next one waits a longer run).

**Verification.** `DualListenEngine` `robustSessionHearsFallbackWithoutTheOfdmBurst` (a Robust
receiver that never saw the OFDM burst hears the ROBUST_MID frame and reports 3 codewords): 0 frames
heard before (verified by disabling the hypotheses), 1 after. `WaveformFollow`
`test_receiver_follows_the_peer_to_the_fallback_geometry` (geometry, constellation, failed-crossing
backoff). ctest 123/123. GUI (with the
other pending changes): hard follow cases (60 s outage, 0 -> 20 dB step, Moderate fade, AWGN ramp
down) 4/4 PASS at 180/107/226/90 s (before 173/131/240/91); the 5 dB seed-49 case that died passes
(298 s on the original seed's rerun).

---

## 2026-11-12 — FEAT(ofdm): compact data frames that say where they sit in their burst (INV-OFDM-FRAME-001)

**Why.** Inside the one-codeword turbo data frame, the v2 layout spent 19 bytes on framing the codec
already provides (magic, type, both callsign hashes, codeword count, header CRC, frame CRC - the turbo
codeword has a CRC-32C): 24 % of a QPSK R1/4 4-codeword frame. And no frame said how long its burst
was: that came only from the descriptor or from the last frame's end-of-turn flag, so a group whose
descriptor and tail were lost was abandoned with no ACK even when its middle decoded (GUI ITU Good
5 dB: a 6-member marker group with a decoded member, the round silent), and a member decoded on its
own kept the descriptorless air ceiling (~11 s) for its ACK.

**What changed.**
- `protocol/ofdm_data_frame.{hpp,cpp}`: FLAGS SEQ POS LEN HCRC + payload in the same turbo codeword
  (same air geometry, same information size); POS = (index << 4) | (count - 1) of the frame among its
  physical turn's DATA frames; the codec CRC-32C seeded from the direction's callsign hashes (addressing
  costs no byte; distinct from the MC-DPSK seed); HCRC = CRC-16 over the header XOR the seed, so a
  failed decode's hard decisions still key chase combining. Payload = information bytes - 8 (v2: - 19).
- Sender: `StreamingEncoder` encodes a session's OFDM DATA frames compact (`setOfdmCompactFrames`, set
  with the session addresses by `ModemEngine::setMcDpskSessionAddresses`), each with its position from
  `encodeBurstLight` (a frame sent alone: 0 of 1); pad frames keep v2. Every capacity sizing session
  OFDM DATA is `v2::ofdmSessionPayloadCapacity` (connection chunker and rung sites, SR-ARQ accept,
  `makeFixedDataFrame` limit). `ULTRA_OFDM_COMPACT_FRAME=0` keeps the v2 layout.
- Receiver: one turbo decode accepts both layouts (`fec::turbo::DecodeOptions::alt_crc_seed`) and
  rebuilds the v2 frame (`ofdm_frame::decodeStatus`); `DecodeResult::physical_index/count`. A member's
  position, where the slicer put it, proves a descriptorless group's N
  (`StreamingDecoder::noteBurstMemberPosition`: the group finalizes and is acknowledged at N); on the
  classic path it replaces the descriptorless air ceiling with the turn's real end.

**Verification.** CTest `OfdmCompactFrame`: every rate x cw round-trips at its compact capacity (v2 +
11 bytes) and rebuilds the v2 frame byte for byte; the position byte for every index/count; another
session's receiver and a receiver outside the session reject the frame; the v2 layout decodes through
the same call; the header CRC identifies a frame with payload errors and is session-seeded; a 4-frame
burst through `StreamingEncoder`/`StreamingDecoder` arrives at compact capacity with each member's
position, a v2 burst without; a descriptorless group with its tail destroyed is lost in the v2 layout
(no callback) and delivered compact (1 position proof, 3 frames). ctest 123/123. GUI: high-SNR set
(Good 20 x2, AWGN 20/25, fade, QSB) 6/6 PASS, goodput +9/0/-8/-4/+2/+2 % vs the previous build; ITU
Good 5 dB batch (8 cases) 7/8 PASS - the failure is BUG-MCDPSK-FALLBACK-GEOMETRY-UNHEARD (a latent
follow bug this run exposed, fixed separately) - total of the 7 comparable cases 1395 s vs 1249 s
before, per case within the historical spread (one -106 s, two equal, four +31..+82 s; the slow ones
lost 12 ms ACKs after the 20 -> 5 dB drop in both builds), descriptors consumed 83 % (85 %). Delivered
frames carry 312 instead of 301 payload bytes at QPSK R1/2 cw 8 (+3.7 %; +18 % at R1/4 cw 4).

---

## 2026-11-12 — FIX(rx): a connected receiver decodes every descriptor it acquires, with the descriptor's fixed bits pinned on a second try (BUG-CONTROL-PRESCREEN-DROPS-DESCRIPTORS)

**What broke.** The OFDM control-first decode skipped any one-codeword control frame whose mean |LLR|
was below 1.5 ("looks like noise"), a pre-screen from the era of OFDM ACK frames and false chirp locks.
On the current LLR scale a real, decodable descriptor reads 0.6-1.5 at the OFDM floor, and in a
connected session the frames reaching this decode come from frame-structure detection (one false
alarm an hour) or an anchored search. GUI ITU Good 5 dB, 24 runs (g6-g8): the sender sent 372
BURST_HEADER descriptors and the receiver consumed 221 - 41 % lost, the group then running on a
latched geometry with no N (abandoned unless its CRC tail decoded; its ACK held to the sender-policy
ceiling). measure_ack_fer desc_light (a production descriptor, ITU Good 5 dB, decode given
acquisition): the pre-screen kept 37 %, the decode alone recovers 63 % (AWGN 5 dB: 0 % -> 79 %).

**What changed.**
- `streaming_ofdm_decode.cpp` control-first path: no mean-|LLR| pre-screen in a connected OFDM
  session (`prescreen_applies = !(connected_ && is_ofdm)`); the LDPC decode and the CRC arbitrate.
- INV-DESC-KNOWN-001 (`frame_v2.hpp` `burstDescriptorKnownBits`): 82 of the descriptor codeword's 162
  information bits are fixed by the protocol (magic, type, VERSION_V2 flags, the descriptor identity
  `kBurstDescriptorIdentity`'s two hashes, two pad bits). A control codeword whose plain decode gave no
  control frame is decoded again with those bits pinned (|LLR| 50) - a shortened (566, 80) code from the
  same air bits - and accepted only as a CRC-valid BURST_HEADER. Offline (QPSK, two-path Rayleigh
  0.5 ms, perfect CSI): FER at Es/N0 5 dB 10.4 % -> 5.2 %, ~2 dB; AWGN ~1.5 dB. Wire unchanged.
  `ULTRA_DESCRIPTOR_KNOWN_BITS=0` = plain decode only (A/B).
- `ModemEngine::transmitBurst` names the identity through the shared constant.

**Verification.** measure_ack_fer `desc_light` (new config; seed 11, 200 trials, decode given
acquisition), plain -> pinned: ITU Good 3 dB 48 -> 69 %, 5 dB 63 -> 84 %, 7 dB 76 -> 93 %; AWGN 3 dB
21 -> 76 %, 5 dB 79 -> 95 %. CTest `DescriptorKnownBits`: the table matches real descriptors bit for bit;
AWGN 2 dB, same 24 channel realizations both arms: 2 -> 8 descriptors consumed, every extra one a
pinned rescue. ctest 122/122. GUI ITU Good 5 dB batch (same 8 cases as g6-g8): descriptors consumed 85 %
(91/107) vs 55-65 %; silent rounds 8 vs ~28 per batch; 8/8 PASS, total 1545 s vs 2121 / 2292 / 2233 s
(two identical-logic batches differ by 8 %). High-SNR set (Good 20 x2, AWGN 20/25, fade, QSB): 6/6
PASS, times unchanged.

---

## 2026-11-12 — FIX(ack): an OFDM single frame carries the end-of-turn marker on every path (BUG-OFDM-SINGLETON-UNMARKED)

**What broke.** A wideband OFDM single frame (a file's last frame, a one-frame repair or RTO resend)
left `Connection` through `on_transmit_` / the timeout batch unmarked: only the burst encoder
stamped OFDM turns (`shouldStampPhysicalBurstEnd`), and those two single-frame paths stamped MC-DPSK
only (`mcDpskTurnEndWireCopy`). The receiver's other proof of a standalone frame - "decoded at an
accepted full anchor" - needs a dual chirp since frame-structure acquisition finds every frame
(BUG-STRUCTURE-MEMBER-STANDALONE), so a decoded single frame kept the descriptorless air gate (~11 s)
and its ACK waited past the sender's whole ACK window, then was dropped on the resend. GUI ITU Good
5 dB, 16 runs at 5d566250/816a9c11: 47 single-frame rounds, 33 silent, 13 of those with the frame
DECODED and its ACK held ("10957 ms of burst still arriving"); one file's last frame decoded three
times in a row without an ACK getting through (g6 seed 45, 172-190 s).

**What changed.** `Connection::physicalTurnEndWireCopy` (renamed from `mcDpskTurnEndWireCopy`) stamps
`PHYSICAL_BURST_END` on the wire copy of a single DATA frame in MC-DPSK and in every OFDM mode, on the
singleton flush and on the last frame of a frame-by-frame timeout batch. The receiver already ends the
turn on that marker (`hasPhysicalBurstEndMarker`).

**Verification.** `WaveformFollow` `test_ofdm_single_frame_ends_its_turn` (wide and narrow; first send
through the real buffered flush, and the RTO resend) - fails before (`wide: the single frame carries
the end-of-turn marker`), passes after. ctest 121/121. GUI ITU Good 5 dB batch g8 (same 8 cases as
g6/g7): every decoded single frame answered (7 of 11 single-frame rounds answered, the other 4 not
decoded) vs g6+g7 13 decoded-but-unanswered of 47; 8/8 PASS.

---

## 2026-11-12 — FIX(ack): a deferred tone ACK that cannot end before the sender's resend is dropped (BUG-DEFERRED-ACK-INTO-RESEND)

**What broke.** Listen-before-ACK defers an asynchronous ACK while the decoder's provisional air gate
says the burst may still be arriving. With the group's descriptor lost, that gate runs to the
sender-policy ceiling (~12 s after the anchor), while the sender resends a short group 8-17.6 s after
its key-up (INFLIGHT-RTO): the held ACK then keyed on the resend. GUI ITU Good 5 dB, drop seed 46 at
17604c19: a delayed SACK held to the ceiling keyed 0.9 s into the resend ("channel clear (confirmed)" -
the energy CCA does not see a 5 dB burst); in that run 8 receiver ACKs were lost (1 at the baseline).
The anchored-backstop withhold (`anchoredBackstopReconfirmFits`) could not catch it: the ACK had left
the ARQ and waited in the frontend's queue.

**What changed.** `connection_policy::deferredToneAckCannotEndBeforeResend(since_anchor_ms, ack_ms,
sender_rto_ms)` - the backstop's arithmetic for a waiting ACK. The GUI (`App::maybeFireDeferredAck`)
and headless TNC (`maybeFireDeferredAck`) poll it before the other sensors and drop the ACK when it
fails (a physically-complete group ACK keeps its own timing). Inputs: `ModemEngine::
msSinceLastGroupAnchor` (audio time since the session decoder's last accepted anchor, OFDM sessions
only; `StreamingDecoder::last_anchor_abs_`) and `ProtocolEngine::expectedPeerResendMs` (the INFLIGHT-RTO
entry for the last framed group). The reference is the latest group start whichever path found it
(`StreamingDecoder::noteGroupStartAbs`: accepted full anchor, descriptor-framed group start, late join).

**Verification.** `ConnectionPolicy`: boundary arithmetic (ends exactly at the guard / one ms later
not), the 12 s ceiling case drops a 3.4 s ACK and keeps a 0.4 s one, unknown inputs defer to the other
gates. ctest 121/121. GUI, 8 paired ITU Good 5 dB runs (with and without, concurrently): 8/8 PASS both;
the drop never fired here - when the resend IS detected, the novelty rule already drops the held ACK;
the drop is the backstop for the undetected resend (the motivating seed-46 case). The arms' totals
(2292 vs 2121 s, identical logic since nothing fired) measure the run-to-run scatter at 5 dB: one seed
swung 406 -> 111 s, so a 20 % effect is not resolvable at n = 8.

---

## 2026-11-12 — FIX(ack): the backstop withhold covers re-confirms with decoded payload (BUG-BACKSTOP-RACES-RTO)

**What broke.** The morning's withhold applied only to pure re-confirms. GUI ITU Good 5 dB seed 46: an
anchored backstop with payload decoded since the anchor (`payload_seen=1`, the descriptor lost) keyed a
3.4 s ACK 1.9 s into the sender's resend; and the same payload's delayed SACK, held by the provisional
air gate to its 12 s ceiling (no descriptor, so no group size), keyed 0.5 s before the resend. Both
were lost, and both blanked this end's receive over the resend's head.

**What changed.** `noteAnchoredBurstNoGroup` applies `anchoredBackstopReconfirmFits` to every
re-confirm; one that does not fit is withheld and `SelectiveRepeatARQ::dropPendingSack` forgets the
pending delayed SACK. The payload is delivered either way; the next ACK, cumulative, reports it.

**Verification.** `ConnectionAdaptive`: a marginal group's payload-seen backstop is withheld (fails
with the old `!payload_seen` scope), a 24.4 s RTO's is sent. Silent-round census, 22 GUI runs at 5 dB
(72 rounds): 37 the receiver's ACK lost (12 keyed into the sender's transmission), 24 a group start
without its descriptor, 11 nothing acquired.

---

## 2026-11-12 — FIX(dual-listen): a listener never learns the session waveform's traffic as idle noise (BUG-PHYSICAL-REF-IDLE-FLOOR-CONTAMINATED)

**What broke.** The MC-DPSK physical SNR's noise reference is max(the inter-chirp gap, the idle
min-statistics floor) (F231). The idle estimator learns from any audio a SEARCHING decoder did not lock
(`observeIdleNoiseCandidate`) - and a dual-listen MC-DPSK listener locks nothing while the session runs
OFDM, so it learned the peer's OFDM bursts as idle noise. When the sender fell back and the listener
became primary, it was mostly busy decoding and rarely refreshed its 3 s ring: the reference read 6-8 dB
high and the 3 dB presence gate failed on every frame below ~9 dB training SNR. GUI ITU Good 5 dB seed 49:
42 of 47 up-crossing picks without a physical reading (the up-crossing needs one), ~800 s on MC-DPSK; a
rerun of the same seed lost 1 in 12 (intermittent: it depends on what the ring held at the flip).

**What changed.** `StreamingDecoder::setIdleNoiseLearning`: `observeIdleNoiseCandidate` learns only when
set. `configureListener` clears it; `setWaveformMode`'s flip sets it on the new primary and clears it on
the new listener.

**Verification.** `DualListenEngine` `listenerThroughOfdmSpellMeasuresFallbackPhysical`: a receiver on
OFDM whose MC-DPSK listener sits through 10.8 s of continuous OFDM at ~7 dB, then the sender's
ROBUST_MID fallback frame - physical SNR MISSING with the learning left on, 6.8 dB with it off.

---

## 2026-11-12 — FIX(follow): a fallback spell keeps the class its OFDM spell measured, pooled (BUG-FOLLOW-SPELL-CLASS-ONE-FRAME)

**What broke.** MC-DPSK frames measure no fading, so a fallback spell's up-crossing pick classified
the channel by the session scalar - the LAST OFDM frame's single fading reading, which on ITU Good
scatters 0.13-0.54 - and then shrank it by the entry classification's standard error
(`entryClassificationFadingIndex`, 0.129/sqrt(N), N = one burst). GUI drop to ITU Good 5 dB, seed 45:
the last OFDM frame before the down-crossing read 0.21 (0.13 the second time), shrunk to 0.08 - AWGN.
Under the AWGN rule the selection is the data-aided reading itself, a lower bound on a fading channel
(-2..+5 dB there), against the AWGN OFDM floor (6 dB): the way back up waited for a lucky reading -
586 s the first time, and the file never finished the second (FAIL at 1505 s; the same seed passed
at 500 s on the baseline by luck: 17 AWGN-rule picks there too).

**What changed.** `Connection::applyWaveformCrossing` (down): before the SNR pool clears, the fading
pooled over its OFDM readings (`clusteredFadingIndex(handshake_only=false)`) and its cluster count are
kept (`follow_spell_fading_`); an up-crossing clears it. `sessionLadderPick` reads the burst's own
fading when its frames measured one, else that spell class, shrunk by ITS cluster count - the session
scalar only when no OFDM spell preceded. The burst-noise log now prints the idle floor and the
reference actually used (diagnostic).

**Verification.** `WaveformFollow` `test_waveform_follow_spell_class_is_pooled_over_the_ofdm_spell`:
OFDM readings around 0.35 with a last one of 0.21, a down-crossing, then a returned frame (data-aided
5.7 dB, physical 9 dB) must command OFDM - fails without the change (AWGN rule). ctest 121/121. GUI,
drop to 5 dB seed 45: FAIL (1505 s) -> PASS 428 s (back up at 199 s instead of 688 s, no AWGN-rule
pick); Good 5 dB seed 49 PASS 517 s.

---

## 2026-11-12 — FIX(follow): a flipped MC-DPSK listener listens for the fallback profile (BUG-LISTENER-KEEPS-SESSION-PROFILE)

**What broke.** Found as the one FAIL of the ITU Good 5 dB batch (seed 48, follow on): the session
connected on MC-DPSK Robust (DQPSK, 4 codewords), crossed up to OFDM and the receiver followed - its
OFDM listener decoded the burst and the decoders flipped, the old MC-DPSK primary becoming the
listener. The sender's OFDM attempt then failed and it fell back to ROBUST_MID (DBPSK, 3 codewords),
the target of every down-crossing. The flipped listener still had the session's Robust profile: it
found each fallback burst (sync quality 20 dB) and sliced it as a 4-codeword DQPSK frame
("MC-DPSK CW0 failed with data energy"), 15 bursts over 330 s, until the sender's ARQ abandoned the
file and disconnected. `updateDualListen` configures a NEW listener for ROBUST_MID; `setWaveformMode`'s
flip reused the old primary as is.

**What changed.** `ModemEngine::setWaveformMode`: when a flip makes the MC-DPSK decoder the listener,
it is configured as a new listener (`applyStoredDecoderSettings` + `configureListener(MC_DPSK)`).

**Verification.** `DualListenEngine` `robustSessionHearsFallbackAfterUpCrossing`: a receiver on MC-DPSK
Robust hears the sender's OFDM frame, follows, then must hear its ROBUST_MID fallback frame - 1 of 2
heard before the fix, 2 of 2 after. ctest and GUI: see the commit.

---

## 2026-11-12 — FIX(ack): a receiver never ACKs into the sender's own transmission at marginal SNR (BUG-BACKSTOP-RACES-RTO, BUG-STRUCTURE-MEMBER-STANDALONE)

**What broke.** Two ways a receiver keyed a tone ACK while the sender was transmitting (half-duplex:
the sender cannot hear it, and the receiver blanks its own receive over what the sender is sending).
Both were found tracing the ITU Good 5 dB stalls (GUI, follow on): the energy CCA cannot stop either
at that SNR - busy is 6 dB over the learned floor and a 5 dB signal reads 6.2 dB.
1. The anchored-burst backstop (an accepted group start whose descriptor never decoded) fires 14.61 s
   after the anchor and asks for a re-confirm ACK. Since the INFLIGHT-RTO table the sender resends a
   short group 8-17.6 s after its key-up, so the re-confirm landed on the resend: in twelve GUI runs at
   ITU Good 5 dB every backstop keyed 0.4-2.1 s into the resend (typically 0.85 s: the decoder also
   timed the window from its search's acceptance, 0.5-1.5 s after the anchor).
2. A frame decoded at an accepted full anchor counted as a STANDALONE turn (its ACK keyed at once).
   That proof was meant for a dual chirp, but frame-structure acquisition (the default since
   `ULTRA_FAST`) finds every connected group start - including a member that survived a lost head.
   GUI ITU Good 5 dB seed 44: the lock landed on the third of four frames; the ACK keyed 2.3 s before
   the sender's key-down (the fourth frame's sync was 47 ms later), was lost, and cost a 15.7 s RTO.

**What changed.**
1. `connection_policy::kAnchoredBackstopWindowMs` (14 610 ms, one constant for the decoder's timer and
   the fit test) and `anchoredBackstopReconfirmFits(sender_rto_ms, ack_ms)`: lead-in + full chirp
   anchor + window + ACK + 500 ms guard must end by the sender's RTO. `Connection::noteAnchoredBurstNoGroup`
   withholds a pure re-confirm (nothing decoded since the anchor) that does not fit: the group is the
   last one this end framed (`last_rx_group_frames_`, the window before any), its RTO the INFLIGHT-RTO
   table both ends build (`SelectiveRepeatARQ::ackTimeoutForFrameCount`), the ACK the LONGEST staircase
   rung (3.4 s: the frontend picks the duration at keying time from readings this end does not see - an
   estimate from the connection's SNR read 0.85 s where 3.4 s was keyed, GUI seed 47). The crater verdict still updates the receiver's command; it rides
   the next ACK. The decoder times the window from the anchor's training start (`detected_abs`).
2. `armProvisionalBurstAirGate(..., proven_full_chirp)` is true only for a dual-chirp lock
   (`!used_structure_anchor`); and every OFDM turn's last frame carries `PHYSICAL_BURST_END`, singletons
   included (`shouldStampPhysicalBurstEnd`: OFDM `frame_count >= 1`), so a single frame - always sent
   behind a full chirp - keeps its immediate ACK whichever detector found it.

**Verification.** `ConnectionPolicy` `test_anchored_backstop_reconfirm_fit`; `ConnectionAdaptive`
`test_anchored_backstop_withholds_reconfirm_that_cannot_end_before_resend` (marginal 4-frame R1/2 group
withheld, payload-seen still ACKs, a 24.4 s RTO sends) - fails with the withhold disabled;
`BurstStructureMemberAnchor` (new CTest, `ULTRA_BURST_ACQ=structure`): head and first two members of a
4-frame burst lost, the third decoded at the structure anchor keeps the air gate (11.3 s remaining), the
marked fourth ends the turn - with the old proof the third read turn-complete and cleared the gate;
`StreamingFramePolicy` (singletons stamp). ctest and GUI: see the commit.

---

## 2026-11-12 — FIX(MC-DPSK SNR): every burst frame measures its own physical SNR (BUG-MCDPSK-PHYSICAL-REPUBLISHED)

**What broke.** The physical SNR (power of the frame's span over the burst-time noise reference,
handoff §2) is measured on a frame's training span. A compact burst's continuation frames have no
training span (`MCDPSKWaveform::processDataOnly`), so the demodulator's latch still held the FIRST
frame's ~85 ms snapshot and `populateDecodeMetrics` published it again for every continuation: one
fade state counted as three readings. The follow up-crossing pick (`sessionLadderPick`, the burst's
`ConnectSnrPool::physicalMeanDb`) and the decoder's distribution ring both took the triplicate as
independent evidence. GUI, ITU Good 0 -> 20 dB step (seed 43, HEAD 81476f26): the first burst at
20 dB read "physical 4.7 dB x3" against a data-aided 12.9 dB (a lower bound) - one snapshot in a
fade, three times - and the crossing to OFDM waited one more burst (131 s against 112 s the day
before).

**What changed.** `MultiCarrierDPSKDemodulator::demodulateDataOnly` ends with
`updateDataSpanPhysicalSNR`: the same in-band (50-2950 Hz) power ratio over the continuation's own
data span (every carrier at the training's unit amplitude), the same 3 dB signal-presence gate, and
a frame that cannot measure publishes nothing (per-frame semantics, external review 2026-07-10
finding 4).

**Verification.** `StreamingMCDPSK` `runCompactBurstPhysicalPerFrame`: a 3-frame compact burst at
AWGN 20 dB with the middle frame sent 6.02 dB down reads 21.1 / 15.1 / 21.1 dB per frame, also
through the first-frame constellation retry (DQPSK burst at a DBPSK receiver: 20.8 / 14.8 / 20.8).
With the call disabled it reads 21.1 / 21.1 / 21.1 and fails. ctest: see the commit.

---

## 2026-11-12 — FIX(decoder): a frame wait times out only while its samples are missing

**What broke.** `checkIfReadyToDecode` tested the frame clock (elapsed since the sync) before
checking whether the required samples were in the ring. When the requirement shrank after a long
wait - a connected MC-DPSK receiver's first-frame slice of a 4-codeword session is 340992 samples
(7.1 s), and the frame turns out to be a 2-CW fixed CONNECT (175104 samples at DBPSK) - the 5.6 s
budget of the smaller requirement had already passed: "Frame timeout after 7072 ms (need=175104
samples, timeout=5648 ms)", the candidate dropped with every sample present. A responder whose
CONNECT_ACK was lost therefore never decoded the initiator's repeats (GUI ITU Good 0 dB seed 47,
"Connect failed after 10 attempts", again after the DBPSK-profile fix of BUG-MCDPSK-CONNECT-AFTER-
DQPSK-PICK). The synchronous engine test could not see it (no wall-clock wait).

**What changed (92e8a26a).** `streaming_decode_policy::frameWaitTimedOut(available, required,
elapsed, timeout)` - true only when samples are missing and the budget is spent; the readiness
check uses it.

**Verification.** `StreamingDecodePolicy` (present -> decode whatever the clock; missing past the
budget -> give up; missing within it -> wait). ctest 120/120. GUI: ITU Good 0 dB seed 47 (the case that failed twice) passes,
218 s with the measured timeout and 343 s without - the responder logged "Duplicate CONNECT from ALPHA
while responder ACK unconfirmed; re-sending cached CONNECT_ACK" and the connection recovered; Good 20
dB 92 s, AWGN 20 dB 66 s, 2-minute dip seed 44 219 s (unchanged); no "Frame timeout" anywhere.

---

## 2026-11-12 — GUI verification of the morning's fixes at HEAD (v22)

ITU Good / AWGN, 7.3 Hz, half-duplex radios, follow on (default), all 9 PASS with both files CRC-clean:
- ITU Good +5 dB 2 KB, seeds 44/45/46: 244 / 95 / 130 s. Seed 44 failed at ~715 s in both arms of the
  window A/B before BUG-LISTENER-WAITS-FOR-CONFIRMATION was fixed (the responder's listener now starts
  at 17.3 s, at connection); seed 46 ran 331 s in one arm (an up-crossing that failed and came back).
- ITU Good 0 dB 1 KB seed 47 with ULTRA_MCDPSK_MEASURED_RTO=1: 217 s (failed "Connect failed after 10
  attempts" before BUG-MCDPSK-CONNECT-AFTER-DQPSK-PICK was fixed).
- AWGN -5 dB seed 44: 208 s (176 s on the burst-tail build; this run lost the last burst's tone ACK
  and waited the formula's 32.8 s - the measured timeout would have saved ~20 s).
- Good 20 dB 20 KB 96 s, AWGN 20 dB 20 KB 65 s (unchanged).
- 2-minute 0 dB dip seed 42, measured timeout on vs off: 215 vs 215 s (before the guard fix 240 vs
  227 s). With it on, the two MC-DPSK timeouts waited 15.5 s (formula, before the first latency
  sample) and 5.1 s (DQPSK guard 3627 ms); no timeout keyed over a late ACK.

Follow matrix at HEAD (f25off, default knobs), 9/9 PASS against the start of the night (f16,
d9c54ff): dips seeds 42/44/46 214/215/228 s (212/229/222), QSB seeds 44/45 220/203 (225/200), dip
length 100/130 s 191/225 (191/225), Good 20 dB 92 (92), AWGN 20 dB 66 (66) - no regression from the
burst-tail, handshake, listener, tail-demote and probe-cap changes.

---

## 2026-11-12 — FIX(rate): a demote at the file tail commits by descriptor (BUG-TAIL-DEMOTE-VIA-MODE-CHANGE)

**What broke.** `tryDescriptorModeSwitch` refused unless the bytes left made a >= 2-frame burst at
the new geometry, but counted `transferred_bytes` - the chunking offset - as sent. At the file tail
every chunk is out and none acknowledged, so it saw 0 bytes and refused; the receiver's demote fell
back to a MODE_CHANGE exchange. GUI QSB seed 44: an 8PSK -> QPSK demote at 237.8 s retried four times
at 10 s into a 2 dB trough and landed at 280.7 s - 43 s, the whole difference between 285-296 s on
this build and 221-225 s on earlier builds whose tail missed the trough.

**What changed.** The bytes the new geometry carries = unchunked bytes + the in-flight bytes the
commit's move-epoch regrid re-queues (`arq_.getTxInFlightBytes()`, only with move-epoch on). An
up-step still waits for a clean boundary (nothing in flight), so it is unchanged.

**Verification.** `WaveformFollow` `test_tail_demote_commits_by_descriptor` (all chunks of a 1.1 KB
file in flight, a QPSK R2/3 command: descriptor commit, no MODE_CHANGE; a MODE_CHANGE without the
fix). ctest 120/120. GUI QSB seed 44 (30 KB): 296 s -> 220 s; MODE_CHANGE requests 1 (4 retries)
-> 0, every switch by descriptor.

---

## 2026-11-12 — FIX(MC-DPSK measured timeout, knob off): the guard covers the receiver's first-frame look-ahead

**What broke (GUI, ULTRA_MCDPSK_MEASURED_RTO=1, follow matrix dip seed 42).** A one-frame DQPSK burst
ended at 122.0 s; the receiver decoded it at 124.83 s and sent its ACK - 2.8 s after the burst, where
ACKs normally come 0.33 s after. The sender's measured timeout (srtt 1.07 s + max(4 rttvar 0.49 s,
ACK 1.07 s) = 3.0 s after the burst) fired 0.14 s into that ACK, keyed the resend over it and lost
it; with back-off the frame cost two timeout rounds (MC-DPSK spell: 4 timeouts in 4 bursts, against
0 in 8 without the knob). Cause: a receiver buffers a whole frame at the slowest constellation before
decoding a first frame (it cannot know which one the sender used), so a one-frame burst at DQPSK is
acknowledged 5184 - 2624 = 2560 ms late.

**What changed.** `connection_policy::mcDpskFirstFrameLookaheadMs` (slowest rung's frame time minus
this rung's: 0 at DBPSK, 2560 ms at DQPSK) is added to the measured timeout's guard. A 3-frame DQPSK
burst: 9264 + 1430 + 3627 = 14.3 s (formula 24.8 s). The receiver-side latency itself is filed
(BUG-MCDPSK-FIRST-FRAME-LOOKAHEAD-LATENCY). The knob stays off until a GUI re-run.

**Verification.** `ConnectionPolicy` (look-ahead 0 / 2560 ms); SelectiveRepeatARQ, WaveformFollow,
ConnectionAdaptive green. Follow matrix with the knob before this fix: 9/9 PASS
(f21: dips 240/229/228, QSB 285/200, dip lengths 191/230, Good 20 92, AWGN 20 65 s).

---

## 2026-11-12 — FIX(follow): the dual-listen listener runs from connection, not handshake confirmation (BUG-LISTENER-WAITS-FOR-CONFIRMATION)

**What broke.** GUI ITU Good +5 dB seed 44 failed in both arms of an A/B: the session started on OFDM
from an optimistic entry pick, no OFDM group decoded, so the responder never confirmed its handshake;
the initiator followed down to MC-DPSK, but the responder's MC-DPSK listener waited for that
confirmation and never ran. The responder released the half-open session at 257 s, the initiator's
ARQ gave up at 711 s.

**What changed.** `ModemEngine::updateDualListen`: the listener wants `connected_` (the responder is
connected once it sends CONNECT_ACK), no longer `handshake_complete_`. INV-DUAL-LISTEN-001 extended.

**Verification.** `DualListenEngine`: a connected responder awaiting confirmation hears the
initiator's MC-DPSK frame (missed with the old condition). ctest 120/120.

---

## 2026-11-12 — FEAT(MC-DPSK): an up-step probes with the lower rung's window

**Why.** The receiver schedules a DBPSK -> DQPSK probe after `ceil(failed probe / clean cycle)`
clean bursts, the failed probe priced as a full DQPSK window plus its timeout. With
ULTRA_MCDPSK_WINDOW_MAX=8 (DQPSK window 6) that is 4 clean bursts instead of 2, and the slower climb
ate the larger window's gain on a 2 KB file (GUI AWGN +3 dB: 210-211 s vs 208 s at window 3, while a
6-frame DQPSK burst is 13 % faster per frame).

**What.** `mcDpskProbeBurstFrames(lower, upper)` = min of the two windows; the probe schedule prices
that burst, and the sender caps its bursts to it after an up-step (`Connection::
mcdpsk_probe_cap_active_`, via the ARQ in-flight cap) until an ACK newer than the commanding one
keeps the rung (a repeated copy of the commanding ACK confirms nothing; a failed probe steps down
and clears the cap). No change at the 3-codeword geometry (both windows 3), which almost every
MC-DPSK session uses; at 4 codewords - the entry pick's "Robust" rung (DQPSK, 1 of 433 picks in the
2026-11-12 GUI runs) or an operator override - the probe is 2 frames (the DBPSK window) and comes
after 2 clean bursts (was 3).

**Verification.** `WaveformFollow` `test_mcdpsk_up_step_probes_small` (fails with the cap removed);
`ConnectionPolicy` probe-schedule checks re-derived (4 codewords: 2 x 3.69 s + 23.5 s = 30.9 s over a
16.1 s clean cycle -> 2). ctest 120/120. GUI A/B with the window knob (AWGN +3 dB, 2 KB, seeds
44/45/46, interleaved): ULTRA_MCDPSK_WINDOW_MAX=8 191/191/191 s vs 3 208/209/209 s (-8.5 %; before
the probe cap the same cells ran 210-211 vs 208 s). Fading A/B before any default change.

---

## 2026-11-12 — FIX(handshake): a connected receiver demodulates a repeated CONNECT at DBPSK (BUG-MCDPSK-CONNECT-AFTER-DQPSK-PICK)

**What broke.** GUI ITU Good 0 dB seed 47 never connected: the responder decoded the CONNECT, picked
a DQPSK session (an optimistic pick, BUG-CONNECT-PICK-LOW-SNR-FADING), and its CONNECT_ACK was lost
in a fade. The initiator repeats the CONNECT at the handshake's DBPSK control profile (#72); the
connected responder sized and demodulated each repeat at its DQPSK session constellation, decoded
none, never replayed its cached CONNECT_ACK, and the initiator gave up after 10 attempts.

**What changed.** When a connected MC-DPSK receiver starts waiting for a fixed CONNECT, its waveform
switches to the control profile (DBPSK R1/4) for that candidate and back to its own constellation
once the candidate is consumed (or to `current_modulation_` if a session data-mode change landed in
between). New invariant INV-MCDPSK-HANDSHAKE-001.

**Verification.** `DualListenEngine`: a responder joined to a DQPSK 4-codeword MC-DPSK session
decodes an unconnected initiator's CONNECT (missed with the switch removed). ctest 120/120
(UltraTncSimAudio run alone: it is real-time and shared the CPU with two GUI gates).

---

## 2026-11-12 — FEAT(MC-DPSK): a measured retransmission timeout (ULTRA_MCDPSK_MEASURED_RTO, default off)

**Why.** `computeMCDPSKAckTimeoutMs` budgets a serial decode as long as the burst (rx_decode =
n x data_ms, "measured ~16 s on the rig" in July, which matches BUG-MCDPSK-ACK-DROPPED's 13 s ACK
hold rather than decoding) plus a partial-SACK hold: 43.6 s for a 3-frame DBPSK burst whose ACK
arrives 18.4 s after it starts. GUI: the ACK arrives 1.43 s after the modelled burst end (p99
1.54 s over 187 bursts). Each lost tone ACK (6 of 80 on ITU Good 0 dB; one even on AWGN -5 dB) cost
~25 s of dead air before the resend.

**What.** With `ULTRA_MCDPSK_MEASURED_RTO=1` (sender side): `SelectiveRepeatARQ::
setMeasuredBurstTimeouts(overhead, frame airtime, guard, extra)` - each first-transmission burst whose
ACK returns gives one sample of the post-burst latency (ACK arrival minus the modelled burst end, the
burst taken as the frames that left in one ARQ tick with the airtime they were sent at, Karn-safe),
RFC 6298 smoothed; a burst's timeout is its airtime + srtt + max(4 rttvar, one ACK airtime) [+ one
frame with ULTRA_MCDPSK_ACK_REPAIR, whose loss ACK comes a frame late], doubled per consecutive silent
timeout round (RFC 6298 back-off: ten rounds still span ~408 s against 435 s), never above the
in-flight table, which governs alone until the first sample. 3-frame DBPSK: 43.6 -> ~20.3 s.

**Verification.** `SelectiveRepeatARQ` 68/68: `test_measured_burst_timeout` (the table before any
sample, no sample from a resent burst, airtime + latency + 4 rttvar, doubling, the table as ceiling,
an ACK ends the back-off) and `..._survives_constellation_change`; both fail with the measured path
removed. ctest 120/120. GUI A/B at HEAD (after the look-ahead guard): ITU Good 0 dB 1 KB, 5
seeds x 2 runs: off 183/199/261/206/243, on 175/204/204/(fail: the handshake bug, since fixed)/173 s
- mean of the passing pairs 221.5 vs 189.0 s (-14.7 %; an earlier 5-seed run -14 %). Follow matrix
(dips, QSB, dip lengths, Good/AWGN 20 dB): mean 183.8 vs 184.8 s, 9/9 PASS each. Stays default off:
its gain and its risk both depend on real-radio latencies the simulator does not have (CAT/PTT, a
receiver's carrier-sense hold under QRM) - for a rig A/B.

---

## 2026-11-12 — FIX(MC-DPSK): a frame that says more follows proves the next slot (BUG-MCDPSK-FALSE-TAIL)

**What broke.** An MC-DPSK burst continuation ran its in-band burst-tail test on every slot: the
next frame's window against a noise reference from the 60 ms centre of one 100 ms inter-chirp gap
(2880 samples, 7.6 % spread, threshold 1.23x). A -5 dB frame reads 1.32x the noise, so a reference
~7 % high ended the burst after its first frame, even though that frame was CRC-valid with MORE_FRAG
and no PHYSICAL_BURST_END - proof the sender had another frame on the air. 24 of 25 burst-tail
decisions in 18 GUI runs were of this kind; each lost the rest of the burst and cost a 25-45 s
timeout (AWGN -5 dB, 1 KB: 349-425 s with four false tails, 176 s without one).

**What changed.** `StreamingDecoder::mc_burst_next_slot_proven_`: set when a frame opens or continues
a burst with its flags saying a frame follows, cleared by a lost (compact) or partial (v2) frame and at
the burst's end. Both continuations (compact `continueMCDPSKCompactBurst`, v2 `continueMCDPSKBurst`)
run the tail test only on an unproven slot (INV-MCDPSK-TAIL-001).

Also two regression tests that failed at HEAD: `OtasimServeSmoke` keys both stations in one tick to
check routing, which half-duplex radios (default since 6373991) cannot hear - it now runs the lobby
`--lobby-full-duplex` (T/R blanking keeps its own `SessionHalfDuplexBlackout`); `UltraGuiOtaClient`'s
source check still named the single-decoder HARQ forwarding replaced by `forEachRxDecoder` in ec8ec13.

**Verification.** `DualListenEngine` / `DualListenEngineV2GapCrash`: a static crash (white noise 5x
the signal RMS) in the inter-chirp gap - 3 of 3 frames on both paths, 1 of 3 with the gate removed.
ctest 120/120. GUI (1 KB, 7.3 Hz, ULTRA_MCDPSK_ACK_REPAIR off/on
interleaved, seeds 44/45/46): AWGN -5 dB 176/175/219 and 176/176/219 s (before: 262/425/262 and
350/349/176), no burst-tail decision after a decoded frame; the 219 s runs lost one tone ACK each.
ITU Good 0 dB 202/200/261 and 232/217/200 s (before: 236/189/287 and 266/217/239); the remaining
timeouts are tone ACKs lost in fades (6 of 80 on Good 0 dB) and lost DQPSK probes.

---

## 2026-11-12 — GUI verification of the night's fixes at HEAD (follow on vs off, same build)

ITU Good unless noted, 7.3 Hz, half-duplex radios, 20 KB (QSB 30 KB); `f16` follow on, `q16` follow
off, two trees in parallel at the same commit; all 38 runs PASS with both files CRC-clean.

| Cells | Follow on | Follow off |
|---|---|---|
| 2-minute 0 dB dip, seeds 42/44/45/46/47/48 | 212/229/225/222/209/221 (219.7) | 217/214/212/206/211/219 (213.2) |
| 40 s QSB, seeds 44/45/46 | 225/200/199 (208.0) | 222/200/198 (206.7) |
| Dip length 70/85/100/115/130/145 s, seed 44 | 167/187/191/214/225/239 (203.8) | 163/179/185/198/215/232 (195.3) |
| Good 20 dB, seeds 44/45 | 92/77 | 92/76 |
| AWGN 20 dB, seeds 44/45 | 66/65 | 66/66 |

Against the start of the night (2c3be02): follow on QSB seed 44 311 -> 225 s; follow off's long
dips 213/234/256 -> 185/215/232 s. With both arms now free of the stale-evidence losses, follow-off
is ~3-4 % faster on 1-2.5-minute 0 dB outages: follow-on crosses at the 60 s patience, spends the
rest of the dip on MC-DPSK and comes back up on the pick of one MC-DPSK burst, while follow-off
resumes at its pre-dip rung on its next resend. Follow-on's value is what follow-off cannot do:
sessions that start below the OFDM floor (step-up 3.5x faster, 2026-11-11) and outages past the ARQ
horizon (~3.5-5 min, where follow-off abandons frames). The patience is the trade-off between
those; it stays at 60 s (WAVEFORM_FOLLOW_DESIGN).

---

## 2026-11-12 — FEAT(mcdpsk): `ULTRA_MCDPSK_ACK_REPAIR` - a lost MC-DPSK frame is repaired at the next turn (default off, A/B pending)

**What is slow today.** Every tone ACK is a turn boundary that triggers the sender's refill, but
the refill resends holes only on OFDM (`sendNextFileChunk`, `is_ofdm && kUnifiedSeqEnabled()`): an
MC-DPSK frame the receiver's ACK reports missing waits out its retransmission timeout (22-43 s at
DBPSK 3 codewords). And when a burst's last frame - or its first - is lost, the receiver sends no
ACK at all. GUI, follow on, ITU Good 100 s dip, seed 44: a DQPSK frame lost at 141 s in the dip's
tail, the channel back at 144 s, the sender's resend at 152 s, the up-crossing at 160 s.

**What the knob does (`ULTRA_MCDPSK_ACK_REPAIR=1`, latched per Connection, same on both stations).**
- Sender: an MC-DPSK file burst starts with the frames still missing (`retransmitInFlightUnacked`),
  as the OFDM burst path does, then tops up with new chunks.
- Receiver: a compact burst whose first frame is lost with data energy goes on at its fixed stride
  (`decodeCurrentFrame` enters the compact continuation from frame 2's slot,
  `mc_first_frame_lost_continue_`): its other frames have no chirp of their own and were lost with
  it. When a compact burst ends - its tail read as noise, or its full window seen - with its last
  frames lost, the decoder reports the turn loss (`finishMCDPSKCompactBurst(turn_over)` ->
  `noteMcDpskTurnLoss`) and `Connection::noteRxMcDpskTurnLoss` sends one end-of-turn ACK of what
  arrived (only while the peer is sending it an object); a later frame that decodes ends the turn
  with its own ACK, which reports the hole. Its burst verdict is a loss
  (`tone_ack_turn_loss_context_`): never a clean burst, never an up-crossing.

**Verification.** `ConnectionAdaptive` 871/871 (new: with the knob the missing frame leads the next
burst, without it it waits). `WaveformFollow` 151/151 (new: a turn-loss ACK at a turn's end, none
without an incoming object or with the knob off; a lossy burst commands no up-crossing - that check
fails without the loss verdict). `DualListenEngine` (new: a 3-frame compact DBPSK burst whose first
frame's data is buried under noise 10x the signal delivers frames 2 and 3 with the knob, nothing
without it; with its last frame buried it delivers frames 1-2 and the decoder reports one turn loss,
flagged as the end of the turn). Dev ctest 112/112. GUI A/B: below.

---

## 2026-11-12 — FIX(follow): an up-crossing needs a physically bounded reading

**What was broken.** The dual-listen listener's first MC-DPSK frame after following the peer down
(mid-dip, 0 dB) reported a data-aided SNR of 40.2 dB (three seeds) or 18.4 dB while its own
training estimate read -5..+5 dB (BUG-LISTENER-DATA-AIDED-OVERREAD, root cause open). Usually the
crossing's pool clear drops that reading and BUG-UPCROSS-STALE-SCALAR's rule holds the command;
when the reading reaches the pool after the clear it stands: GUI, ITU Good 2-minute 0 dB dip,
seed 46 - "pick OFDM_CHIRP 8PSK R2/3 (sel 18.4 dB; reading 18.4, physical 0.0 dB x0) -> COMMAND
OFDM" at 109.4 s, a failed probation (no ACK for the first OFDM burst), a doubled run, and the
return to OFDM 4 s later and two rungs lower (229 s against 213 s).

**What changed.** `upCrossingWordForAck` names an OFDM rung only when the burst's readings include
a physical SNR (training-span power over burst-time noise): without one nothing holds the usable
reading under the channel (usable <= channel). In every GUI run tonight, 167 of 170 up-crossing
commands carried a physical reading; the three without one were the false ones.

**Verification.** `WaveformFollow` 146/146 (new: a 40.2 dB reading with no physical SNR commands
nothing; fixtures that expect an up-crossing now feed a physical reading; the check fails without
the rule). Dev ctest 112/112. GUI (HEAD, follow on): seed 46's 2-minute dip 222 s
against 229 at 7fb494a; the one OFDM pick without a physical reading in the whole batch (11.7 dB at
0 dB, mid-dip) was held, and every run still commanded its return (one command per run).

---

## 2026-11-12 — FIX(sim fidelity): a transmission queued behind one on the air keeps the station keyed (BUG-SIM-TX-KEYED-EARLY)

**What was broken.** The GUI's sim TX path (`doQueueRealTxSamples`, OTASim) set
`tx_end_time_ = now + this frame's length` for every queued transmission, and clears
`tx_in_progress_` at that time; the hardware path clears it when the audio queue drains. A frame
queued while another was still playing therefore ended the station's keyed state early. GUI, follow
off, ITU Good 100 s dip, seed 44: a MODE_CHANGE queued behind a 6.4 s burst at 142.68 s cleared
`tx_in_progress_` at ~144.2 s while the station transmitted until ~150.4 s; the MODE_CHANGE retry
deadline, which holds while keyed (BUG-MC-RETRY-SPURIOUS), started 6 s early and fired at
152.58 s - while the peer's ACK (sent 151.18 s) was still in the decoder's backlog (it runs ~2 s
behind live audio). The retry keyed over it and the ACK was lost; the exchange needed two retries
(22 s). The peer had decoded every copy.

**What changed.** `App::keyedUntilAfterQueuing(duration)`: a transmission queued behind audio still
on the air keys after it (start at the previous end), on both the sim and the hardware path (the
latter's flag already followed the queue; its `tx_end_time_` feeds the in-QSO DATA deferral).

**Verification.** Builds (`ultra_gui`). GUI (HEAD): Good 20 dB 20 KB 92/77 s and AWGN 20 dB 66/65 s
in both follow arms (unchanged); the only MODE_CHANGE exchanges left in 38 runs are the file-tail
demotes of BUG-TAIL-DEMOTE-VIA-MODE-CHANGE, which no longer race an undecoded ACK. Also seen in the same exchange, not changed:
the MODE_CHANGE retry fires right after the peer's ACK ends, before the decoder has processed it
(listen-before-ACK's evidence rule has no counterpart for control retries).

---

## 2026-11-12 — FIX(escape): a stuck frame is one the peer's ACKs keep reporting missing, not one resent into silence

**What was broken.** The stuck-frame escape ("frame stuck, 5 retx at current rate") counted every
retransmission, and the escape-evidence rule only asked that the latest round drew an ACK. After a
long dip the first ACK at the return therefore carried the dip's silent resends as evidence: GUI,
follow off, ITU Good dips of 100/130/145 s (seed 44) - 142.7 s "frame stuck, 8 retx", 174.3 s
"9 retx", 189.8 s "11 retx", each right after the first (partial) ACK of the returned channel,
each dropping 8PSK R2/3 -> QPSK R3/4; its MODE_CHANGE, queued behind the burst, collided twice and
committed ~22 s later. 3 of 17 follow-off runs; the dip-length cells it hit ran 213/234/256 s
against 191/228/241 with follow on.

**What changed.** `TXSlot::heard_miss_count`: every fresh ACK (after the stale, epoch and
duplicate guards) increments it for each frame still outstanding; a retransmission timeout does
not. Reset with `retry_count`. `maybeEscapeStuckFrame` compares
`maxInFlightHeardMissCount()` with the threshold (default 5) and logs both counts.

**Verification.** `SelectiveRepeatARQ` 66/66 (new: six timeouts count no heard miss, each fresh
ACK without the frame counts one). `WaveformFollow` 145/145 (new: one frame resent six times into
silence, then an empty ACK, holds the rung; five ACKs without it drop a rung; the first check fails
on the old retry count). `ConnectionAdaptive` 861/861. Dev ctest 112/112. GUI (HEAD, follow off): dip-length sweep, seed 44,
163/179/185/198/215/232 s against 163/181/213/199/234/256 at 2c3be02 (the 100/130/145 s cells were
the ones the stale escape hit); no stuck-frame escape fired in 38 runs (19 per follow arm).

---

## 2026-11-12 — FIX(follow, escape): a crossing waits for its round's verdict; the collapse escape is inert under the receiver authority

**What was broken (GUI, ITU Good 40 s QSB, seed 44, follow on: 311 s against 236 s off).**
1. The sender's down-crossing was polled every tick, so the silence clock passing the patience
   crossed in the middle of a round: at 104.8 s the sender resent a 4-frame QPSK R2/3 burst at
   20 dB (the first trough over); at 110.65 s, with that burst still on the air, it crossed to
   MC-DPSK ("silent 60000 ms") and abandoned it.
2. The collapse escape was not inert under the receiver authority, as the escape-evidence entry
   below claimed: under authority it counts only retransmission timeouts, and the evidence rule
   asks only that the latest round drew an ACK - so two silent rounds followed by an empty ACK at
   a trough's end fired it on the trough's rounds. 181.4 s: 8PSK R2/3 -> QPSK R3/4 via MODE_CHANGE,
   lost in the trough's tail, retried twice (10 s each) on a returned channel (also 172 s in the
   earlier 294 s run).

**What changed.**
1. `maybeCrossDownOnCollapse` decides only at a round boundary: this tick's timeout staged the
   resend (`staged_timeout_batch_`). A round in flight is evidence still to come.
2. `maybeCollapseEscape` returns under `rxRateAuthorityEnabled()`. Silence is no evidence against
   the rung, and the receiver's crater verdict commands a rung that really is too high; with the
   authority off the sender is the only driver and the escape acts as before (ConnectionAdaptive).
   The authority's header comment said the sender's silence escapes "stay live (the receiver cannot
   command through a blackout)" - a demote cannot land in a blackout and the receiver commands
   after it; corrected.

**Verification.** `WaveformFollow` 140/140 (new: past the crossing time but mid-round no crossing,
then at the round's timeout it crosses; under the authority two silent rounds and an empty ACK
hold the rung; each check fails with its fix removed). `ConnectionAdaptive` 861/861 (authority
off). Dev ctest 112/112. GUI (7fb494a, follow on, ITU Good,
7.3 Hz, half-duplex): 40 s QSB 221/201/198 s against 311/200/198 at 2c3be02 (the seed-44 run that
showed both defects); 2-minute 0 dB dips 215/213/210/229/214/226 (217.8 mean; 219.8 at 2c3be02);
dip-length sweep 70-145 s, seed 44, 159/187/210/218/225/238; interleaved with follow off on the same
build, seed 45: 161/171/192/205/221/237 against 163/192/183/224/239/255 (197.8 vs 209.3 s, follow on
ahead at 5 of 6 lengths); Good 20 dB 20 KB 97/77, AWGN 20 dB 66/65 (unchanged). All PASS, CRC OK.

---

## 2026-11-12 — FEAT(rate): `ULTRA_ENTRY_PROBE=0` starts the first OFDM group at the connect pick (rig A/B knob)

The receiver authority sends every session's first coherent group at QPSK R1/2
(`capRxAuthorityInitialRung`). In the 2026-11-12 GUI matrices (245 sessions at 20-25 dB) that group
supported the connect pick every time (243/243 with a verdict), at a cost of ~3-5 s per session; on
the rig, five MPG@20 transfers that started at R3/4 had left every first group incomplete
(BUG-ENTRY-PROBE-COST). The answer needs the rig, so this only adds the switch: `ULTRA_ENTRY_PROBE`
(default ON = unchanged; `0` = the first group at the pick; lockstep), read at both call sites
(`entryProbeCapEnabled`). Dev ctest 112/112 (the default path is the one the existing tests cover).

---

## 2026-11-12 — FIX(follow): an up-crossing needs a reading from the burst it acknowledges (BUG-UPCROSS-STALE-SCALAR)

**What was broken.** The receiver commands an MC-DPSK -> OFDM crossing from `sessionLadderPick`
on the readings of the burst its ACK closes. With no qualifying reading in that span,
`rateSelectionSnrDb` falls back to the session's scalar `measured_snr_db_`, which a down-crossing
does not clear: it still holds the last OFDM reading from before the fade. A dual-listen receiver
that follows the peer down clears the pool with the crossing - the reading of the frame that
triggered it included - so its first MC-DPSK ACK always ran on that scalar. GUI, ITU Good 2-minute
0 dB dip, seed 42 (follow on, 228 s against 214 s off): at 106.5 s, in the dip, BRAVO followed the
peer to MC-DPSK and 23 ms later commanded OFDM 8PSK R2/3 ("reading 18.6, physical 0.0 dB x0"). The
crossing could not happen at 0 dB, its failure doubled the up-crossing run to 2, and when the
channel came back at ~162 s the first clean 20 dB burst only counted one of two: OFDM resumed at
177.7 s, one MC-DPSK round (8 s) late. Follow-off had resumed at 165.5 s.

**What changed.** `SessionPick::burst_reading`: false when the pool (if on) holds no reading from
the burst span; `upCrossingWordForAck` then names no OFDM rung (the gate's streak resets, nothing
fails, the run stays). The log says "none from this burst, no evidence".

**Verification.** `WaveformFollow` 137/137 (new: a receiver that followed the peer down does not
command OFDM on the pre-fade 18.6 dB, its run stays 1, and a burst reading 22 dB then commands it;
the check fails without the fix). Dev ctest 112/112. GUI (7fb494a, which includes it): seed 42's
2-minute dip 215 s against 228 at 2c3be02, no up-crossing commanded in the dip; seeds 45 and 47 hit
the same pattern and were held ("none from this burst, no evidence"); seed 46 commanded OFDM from a
reading that reached the pool after the clear - the listener over-read fixed in the entry above.

---

## 2026-11-12 — FIX(cfo): preamble-less acquisition uses the burst's own CFO when nothing is tracked (BUG-STRUCTURE-ACQ-DROPS-CFO)

**What was broken.** Structure acquisition (`detectFrameStructure`, the default group-start
detector) measured the burst's LTS1->LTS2 rotation, logged it (`resid_cfo=+7.39 Hz (known 0.0)`)
and handed the decoder the tracked value it had searched at. A decoder with no measured CFO - a
cold one, a receiver that joined without a handshake (`ultra prx`, monitors) - then demodulated
every frame at the 0 Hz default, and the LTS stage may correct at most the 5 Hz dual-chirp
phantom bound. The light-LTS sync had the same gap.

**What changed.** `SyncResult::measured_cfo_hz` (NaN by default): structure acquisition reports
the tracked value plus the measured rotation (unambiguous to +-fs/(2 L) = +-21.4 Hz); the light-LTS
sync reports its pair's Schmidl-Cox rotation with the marker removed (+-10.7 Hz around the value it
searched at, the range its marker decision assumes). `searchForSync` acquires on it only when
`CFOTracker::established()` is false, as the chirp under INV-CFO-005; a burst that then fails
revokes it (INV-CFO-006). A session's receiver holds the handshake's CFO, so the GUI path does not
change. `EVMSnrCalibration` now seeds its decoder with the session CFO (0 Hz, the truth) as a
session does: run cold, it measured acquisition (16QAM R1/2 at 20 dB moved from inside the 2.0 dB
gate to its edge; QPSK R1/4 at 10 dB read 0.2 dB lower with a one-burst estimate than with a
perfect prior).

**Verification.**
- `FrameStructureDetector` 8. (new): -15..+15 Hz, searched cold or at the tracked value, measured
  within 1.6 Hz at 10 dB (worst 0.82) and 0.6 Hz at 20 dB (worst 0.29), marked starts included.
- `measure_ack_fer --config data4_light --cfo-hz` (AWGN 25 dB, QPSK R1/2, cold per frame, 10
  frames): 9/10 at 0, +7.3, -7.3 and -10 Hz (was 0/10 at +7.3; the miss is BUG-HARNESS-003's first
  frame).
- `ultra prx` with `ULTRA_BURST_ACQ=structure`, a 12 kHz WAV at 18 dB in-band with 4 OFDM frames
  (QPSK R1/2, 8PSK R2/3, 16QAM R3/4, 32QAM R2/3): 4/4 at 0, +7.3 and -15 Hz; the previous build:
  4/4, 0/4, 0/4.
- Dev ctest 112/112.

`prx` and the GUI's OFDM monitor modes keep the chirp preference
(`preferChirpAcquisitionWithoutHandshake`): the chirp reaches +-50 Hz on chirped bursts, the
structure measurement aliases beyond +-21.4 Hz.

---

## 2026-11-12 — FIX(follow): hearing the peer ends the sender's silence

The sender's down-crossing (OFDM -> MC-DPSK) fires on two retransmission timeouts without an ACK
(`follow_silent_rounds_`) once the patience has run out. Only a round with progress reset that count;
an empty tone ACK and the peer's control frames did not. GUI, ITU Good 40 s QSB, seed 44 (climb-cap
build, 294 s against 210 s for the build without it): during the second trough an escape's
MODE_CHANGE went out and was lost twice; its third copy was ACKed after the channel came back, the
sender applied 8PSK R2/3 and flushed a burst, and 0.2 s later crossed to MC-DPSK on the two silent
rounds from inside the trough ("silent 60014 ms"). It spent 15 s on MC-DPSK at 20 dB and met the
third trough with data left. (The faster run had drawn an empty ACK with a demote command in the
trough instead; the climb cap only moved the bursts by a fraction of a second.)

Now any ACK round (`noteArqRoundOutcome`, empty or not) and any CRC-valid frame from the peer
(`onFrameReceived`, beside the receiver's own silence reset) clear the count: the crossing needs two
timeouts in a row with nothing heard. An empty ACK means the peer decoded the descriptor; whether
its data fails is the receiver's call (two empty groups at the floor command MC-DPSK). The escape
evidence (`rto_rounds_since_peer_ack_`) stays tied to ARQ rounds: resetting it on a control frame
would let retry counts from the trough demote the returned link (BUG-ESCAPE-STALE-AFTER-DEAD-CHANNEL).

Tests: `WaveformFollow` 133/133 (new: two timeouts then a peer frame, or then an empty ACK, do not
cross; two more timeouts do). Each half fails its check when removed. Dev ctest 112/112.

---

## 2026-11-12 — FIX(decoder): ring positions are converted under the lock that copied the samples

Two decode paths copied ring samples under the buffer mutex and converted the ring position to an
absolute sample afterwards, reading `total_fed_` and `write_pos_` unlocked: audio fed in between
moves both, so the burst block (`tryDemodulateNextBurstFrame`) or the sync-recovery retry buffer
(`decodeCurrentFrame`) could be stamped with another position than the samples it holds (its CFO
pre-correction phase and training position follow that stamp). Both now take the position from the
same locked ring state as the copy. Found reviewing the ThreadSanitizer sweep (the atomic fed
counter had made those reads defined, not consistent). Dev ctest 112/112; EngineConcurrency clean
under ThreadSanitizer.

---

## 2026-11-12 — FIX(ack): a startup probe's launch-ACK copy is not a monitor candidate (BUG-STARTUP-PROBE-COPY-DISARMS-MONITOR)

The same mechanism as the crossing ACK's copy (2026-11-11): a CRC-valid detection the tone-ACK
monitor delivers has already disarmed it, so consuming the flagged copy of the ACK that launched a
latent startup probe in `onToneBurstAck` could leave the probe's own verdict unheard. The acceptance
predicate now rejects it while the probe is airborne; an unflagged ACK (the probe's verdict) stays a
candidate. Latent: no GUI run has committed a startup probe. Test
`WaveformFollow` `test_startup_probe_launch_copy_is_not_a_candidate` (fails without the rule).

---

## 2026-11-12 — FIX(rate): one group climbs one rung (BUG-POST-CROSSING-OVERCLIMB)

**What was broken.** The EVM climb (`EvmRateSelector::bestReliable`, the default via `ULTRA_FAST`)
lifts the rung to the best one the window's frames say decodes reliably. The window was "ready" at
4 frames - about one group - while its design assumed ~4 groups spanning several coherence times.
A group's frames are adjacent in time (one fade realization on Good: Tc ~4 s against a 5-8 s
group), so after anything that empties the window - a waveform crossing, a new connection - one
group at a fade crest certified a jump of several rungs: 8PSK R2/3 -> 32QAM R2/3, and the next
9-frame 32QAM group failed whole (GUI, ITU Good 20 dB, two seeds: ~13-14 s each).

**Fix.** `kMinGroupsForMultiRungClimb = 2`: until the window holds frames from two groups
(`groupsInWindow`, one ordinal per observed group), the climb is capped at the next enabled rung
above the incumbent. Demotions are unchanged; a window of two agreeing groups jumps as before.

**Tests.** `EVMRateSelector` `test_multi_rung_climb_needs_two_groups` (one group: next rung only;
two: ready; the window keeps its last 20 frames' groups; a long single group is one realization;
a reset empties it). `WaveformFollow` `test_first_ofdm_group_climbs_one_rung` at production
defaults: crest frames from 8PSK R2/3 command at most the next rung, a second group goes further
(fails without the cap).

**GUI (2026-11-12, follow on, cap vs the same tree without it, 7.3 Hz, half-duplex):** ITU Good
2-minute 0 dB dips 213/214/218/213/223/242 s vs 213/220/223/231/210/213 (means 220.5 vs 218.3;
per-seed differences 0/-6/-5/-18/+13/+29, the two slow seeds lost their time in the MC-DPSK spell,
which the cap does not touch); Good 20 dB 20 KB 97/76 vs 97/76; AWGN 20 dB 20 KB 66/66 vs 64/63 and
AWGN 25 dB 30 KB 82/81 vs 79/79 - the cap's price on a clean channel, one group at 16QAM R2/3 before
32QAM R2/3 (~2-3 s); QSB 294/205 vs 210/208, the 294 being the follow silence bug (fixed below),
not the cap. Kept: it guards the one-group crest jump. A one-group stationarity exemption was
measured and rejected: within-group EVM spread is 0.13-0.35 dB on AWGN and 0.77-3.3 dB on Good,
but a slow Good crest reads 0.43 dB. All PASS, CRC OK.

---

## 2026-11-12 — FIX(escape): silence is no evidence against the rung (BUG-ESCAPE-STALE-AFTER-DEAD-CHANNEL)

**What was broken.** Under the receiver authority the collapse escape counts only retransmission
timeouts (its "ack-silence self-rescue" charter), and the stuck-frame escape counts retries of any
cause. In a dead channel both fired: the collapse escape's MODE_CHANGE retried into the silence,
and at the return a "frame stuck, 5 retx" drop demoted 8PSK R2/3 -> QPSK R3/4 although that same
8PSK burst decoded 4/4; its MODE_CHANGE was queued behind the burst, collided with the burst's ACK
and took 22 s (GUI, follow off, ITU Good dip, seed 46). A dead channel or return path kills every
rung; when the rung really is too high the peer still hears the rung-independent descriptor and
anchor and answers (crater ACK, anchored-burst backstop), and under authority commands the rung.

**Fix.** `escapeHasPeerEvidence`: both escapes require that the latest round drew an ACK
(`rto_rounds_since_peer_ack_ == 0`, reset by any ACK round, progress or not). Under authority the
collapse escape is therefore inert (silence is waveform follow's, via its silence clock); a stuck
frame amid deliveries still escapes. (Not quite: an empty ACK after two silent rounds still fired
it; made explicitly inert under the authority in the entry above.) Also:
`ULTRA_COLLAPSE_ESCAPE_ROUNDS=0` now opts out as its
comment always said (the parser accepted only 2-8, so 0 read as the default 2 - ConnectionAdaptive
pinned it to 0 believing it off).

**Tests.** `WaveformFollow` `test_escape_needs_the_peer_heard`: a timeout round removes the
evidence, a crater ACK restores it; two zero-progress rounds in silence hold the rung, the same
count right after an ACK round drops it (the positive control); the silence check fails without
the rule. ConnectionAdaptive 861/861, dev ctest 112/112.

**GUI (2026-11-12, follow off, with the climb cap, vs 94d0fa4 follow off):** ITU Good 2-minute 0 dB
dips 215/200/211/207/219/219 s vs 227/229/222/235/235/233 (means 211.8 vs 230.2, -8.0 %); 40 s QSB
230/200 vs 224/208. At 2c3be02 (follow off): dips 214/210/210/207/213/218 (212.0), dip-length sweep
(seed 44, 70-145 s) 163/181/213/199/234/256. All PASS, CRC OK.

---

## 2026-11-12 — FIX(threads): a ThreadSanitizer sweep of the receiving engine (BUG-DECODER-THREAD-RACES)

**Why.** Two decode-thread crashes in the MC-DPSK chirp search (BUG-CHIRP-SEARCH-SEGV) coincided with
the main thread rebuilding an MC-DPSK waveform, and dual-listen runs two decode threads. New CTest
`EngineConcurrency`: an asynchronous engine decodes MC-DPSK and then OFDM frames on its decode
threads while the main thread replays the GUI's mode-change callback (setMCDPSKProfile / setDataMode
/ setFixedFrameCodewords, ~300 times), transmits OFDM data in the gaps, crosses waveforms, and a
render thread reads the constellation, the stats and carrier sense; the delivery callback encodes
a tone ACK on the decode thread as the protocol does. Built with `-fsanitize=thread` (a local
`build_tsan`; CI runs ASan/UBSan only).

**Races found and fixed.**
- `FrameInterleaver::ensureTablesInitialized`: static permutation tables built lazily behind a plain
  bool; the encoder (TX) and the decoder (deinterleave) could both build them at first use (two
  threads resizing the same vectors = heap corruption, which can fault anywhere later), or a reader
  see the flag before the data. Now `std::call_once`.
- `demapQAM32`'s constellation table: the same pattern; now a function-local static initializer.
- `StreamingDecoder::fixed_frame_codewords_` (written by the engine's thread, read to size every
  frame on the decode thread), `SyncRingBuffer::total_fed_` (read without the lock for logging and
  progress), `ModemEngine::waveform_mode_` (written by a crossing - on a sender from the tone-ACK
  path on the decode thread - read by carrier sense and the display): atomics.
- 24 function-level `static int`/`bool` log throttles in the sync, equalizer, demap, modulator and
  file paths, shared by both decode threads and the TX path: atomics.

**Tests.** `EngineConcurrency` and `DualListenEngine` run with zero ThreadSanitizer reports (three
before the fixes; one more appeared once the OFDM phase was added). Plain build: 8 frames decoded
across 296 reconfigurations, 4 of them OFDM with this station keying in every gap. Dev tree ctest
112/112.

---

## 2026-11-11 — GUI verification of 94d0fa4 (the night's fixes, file-ledger fix included)

Same rig as the matrix entry below, both arms on the committed build. Every cell PASS with the file
CRC verified; no crash report.

| Cell | follow on | follow off |
|---|---|---|
| Dip 20 -> 0 -> 20 dB, 20 KB, seeds 42/44/45/46/47/48 | 231/225/224/228/208/214 = 221.7 | 227/229/222/235/235/233 = 230.2 |
| QSB, 30 KB, seeds 44/45 | 213/208 | 224/208 |
| AWGN 25 dB, 30 KB (32QAM R2/3 <-> 16QAM R2/3 territory), seeds 44/45 | 79/79 (4.5 kbps) | 79/79 |
| ITU Good 20 dB, 4 KB | 46 | 46 |

Dips paired -8.5 s (-3.7 %); seed 47, which lost a chunk to BUG-FILE-REQUEUE-WITHOUT-ARQ-ABORT before
the fix, completes in 208 s.

---

## 2026-11-11 — GUI: the follow matrix after the night's fixes (dual-listen follow vs follow off)

Two real stations over OTASim, ITU Good unless noted, CFO 7.3 Hz, half-duplex radios; seconds, every
cell file-CRC-checked. "on" = follow (the default), "off" = `ULTRA_WAVEFORM_FOLLOW=0`, same build
(carrier-sense, resend-marker, one-frame fallback, burst-local pick evidence, crossing-ACK copy
fixes); "old off" = follow off before tonight (the carrier-sense bug in both arms).

| Cell | on | off | old off |
|---|---|---|---|
| Dip 20 -> 0 -> 20 dB (118 s), 20 KB, seeds 42/44/45/46/47/48 | 228/229/223/212/233/223 = 224.7 | 229/228/222/235/234/242 = 231.7 | 218.0 |
| Dip length sweep 70/85/100/115/130/145 s, seed 44 | 171/178/187/225/231/238 | 162/172/215/223/229/241 | - |
| QSB, 40 s dips to 2 dB every 90 s, 30 KB, seeds 44/45/46 | 212/205/212 | 213/200/216 | 312/331/334 |
| Total outage 60 s, seeds 44/45 | 176/162 | 159/159 | 160/160 |
| Steady ITU Good 20 / AWGN 20 dB, 4 KB | 46 / 53 | 46 / 52 | 55 / 59 |
| Step-up 0 -> 20 dB at 60-70 s, 4 KB | 103 | 364 | 364 |

Paired: dips -7.0 s (-3.0 %, 6 seeds), length sweep -2.0 s (6 lengths: +9/+6 just past the 60 s
patience, -28 at 100 s), QSB even (40 s dips never cross now; before the carrier-sense fix OFDM's
slow recovery pushed the silence past 60 s), 60 s outage +10 s (the crossing lands as the channel
returns: the patience's worst case), step-up 3.5x faster. All PASS except one latest-code dip
(seed 47) lost a 936-byte chunk to BUG-FILE-REQUEUE-WITHOUT-ARQ-ABORT (fixed below; not a follow
bug - any 32QAM R2/3 <-> 16QAM R2/3 move with chunks in flight). The carrier-sense fix alone made
steady transfers 10-16 % faster and QSB 36 % faster in both arms; it made follow-off dips ~14 s
slower (BUG-ESCAPE-STALE-AFTER-DEAD-CHANNEL: the false busy used to hold the dip's escape retries).
Seed 42 of the latest code (the fading fix, d11): 218 vs 228; the sender then climbed 8PSK R2/3 ->
32QAM R2/3 on one group and cratered on two seeds (the OFDM controller's post-crossing climb, open).

---

## 2026-11-11 — FIX(file): the file layer re-queues only what the ARQ abandons (BUG-FILE-REQUEUE-WITHOUT-ARQ-ABORT)

**What was broken (data loss).** `applyDataMode` re-queued the file's pending chunks on every
geometry change, before reconfiguring the ARQ. A modulation-only move - 32QAM R2/3 <-> 16QAM R2/3,
both 16 codewords, on the default ladder since the 32QAM R2/3 rung shipped (v0.6.2) - does not abort
the ARQ's in-flight frames (`setCodeRate` / `setFixedFrameGeometry` early-return): the ARQ kept and
retransmitted them while the file layer rewound and re-sent their bytes as new frames. Their acks
then counted against the reset ledger (acked 31 > sent 29), so the next real abort (a rate change)
saw "nothing pending" and re-queued nothing: a 936-byte chunk was never sent again, the sender
reported the file complete and disconnected, the receiver held everything after the hole (GUI, ITU
Good dip, seed 47: FAIL, no file). The code comment claiming the mod-only case never occurs on the
default path was false; corrected.

**Fix.** `SelectiveRepeatARQ::txAbortGeneration` advances whenever in-flight frames are abandoned
(rate change, frame-geometry change, `abortPendingTx`); `applyDataMode` re-queues the file's pending
chunks after `configureArqForCurrentDataMode`, and only if that generation moved. The HARQ flush on
any geometry change is unchanged. The SACKed-frame salvage now runs before the re-queue, so the
re-queue skips peer-confirmed ranges it reports.

**Tests.** `ConnectionAdaptive` `test_mod_only_move_keeps_the_file_ledger_with_the_arq`: chunks in
flight at 32QAM R2/3; a move to 16QAM R2/3 keeps the ARQ's frames and the file's pending count and
remaining bytes; a move to 16QAM R3/4 abandons the frames and re-queues exactly their chunks (the
second check fails with the old immediate re-queue). ConnectionAdaptive 861/861.

---

## 2026-11-11 — FIX(gui): the render thread reads only the decode thread's constellation snapshot (BUG-GUI-CONSTELLATION-RACE)

**What was broken.** The GUI render loop's `getConstellationSymbols` called into the decoder's
waveform; the decode thread may rebuild that waveform's demodulator (configure) mid-decode without
the buffer lock, so the render thread locked a freed mutex: SIGSEGV in
`OFDMDemodulator::getConstellationSymbols` (crash reports 2026-11-09 01:11 and 2026-11-11 21:09; the
second killed the receiver of a GUI QSB run). Not new with dual-listen, but crossings add
reconfigurations.

**Fix.** `getConstellationSymbols` / `getConstellationModulation` return the snapshot the decode
thread captures (`captureConstellationSnapshot`, which owns the waveform there), now also taken on
every MC-DPSK delivery. The display holds the last decoded constellation until the next decode or a
reset, as the live read did.

**Also.** `ChirpSync::initFFT`'s double-checked flag is an acquire/release atomic (a plain bool let a
weakly ordered CPU see it before the template data: a null vector read at address 0, the signature
of two decode-thread crashes in `detectChirpTemplateFFT` this morning, BUG-CHIRP-SEARCH-SEGV, open).

**Tests.** `DualListenEngine`: a second thread reads the constellation and its modulation throughout
decoding and two crossings (the race check under the sanitizer build). Dev tree ctest 111/111.

---

## 2026-11-11 — FIX(follow): a fallback spell keeps the measured channel class (BUG-FOLLOW-SPELL-FADING-AWGN)

**What was broken.** The decoder's fading index comes from OFDM LTS measurements (and the handshake's
shared-chirp view); a decoder that never ran one reports 0.0. Dual-listen gives MC-DPSK its own
decoder, so in a fallback spell every MC-DPSK frame told the connection "fading 0.0 = AWGN": the
first frame overwrote the session's measured class (Good 0.52), and the up-crossing pick took the
AWGN branch - the raw reading against the 6 dB AWGN floor, no fading basis, no physical bound (GUI,
ITU Good dip, seed 46: the returned frame read 5.7 dB, physical 17.6, and stayed on MC-DPSK another
cycle; every return landed on the raw reading's rung). The receiver's MODE_CHANGE log showed it:
`local_fading=0.00 AWGN` on an ITU Good channel.

**Fix.** `StreamingDecoder::hasLastFadingIndex` (set by every measurement, `noteFadingIndex`;
cleared by `reset()`; carried by the half-open handshake snapshot) -> `ModemEngine::hasFadingIndex`
-> the shared binding gives the protocol NAN (absent) when the frame's decoder never measured one.
The connection keeps its measured class (`setChannelQuality` updates it only from finite values)
and the pool readings carry no fading, so the pick falls back to the session's class. Doppler and
delay spread are properties of the path, not of its level: a dip does not change them, and the
pre-dip OFDM measurement is the best evidence a spell has. Frontend hooks keep the old value (the
TNC prints it as a number).

**Tests.** `DualListenEngine`: the MC-DPSK frame reaches the protocol with fading unmeasured, the
OFDM frame with it measured. `WaveformFollow` `test_waveform_follow_spell_keeps_the_measured_channel_class`:
with absent fading the returned 5.7 dB frame (physical 17.6) commands OFDM on the session's Good
class; the control reading it as AWGN stays. Dev tree ctest 111/111. GUI: see the GUI matrix entry above (2026-11-11, after the night's fixes).

---

## 2026-11-11 — FIX(cca): digital silence is no noise observation (BUG-CCA-SILENCE-FLOOR)

**What was broken.** Since the half-duplex simulator (6373991), a station's receive is digital
silence while its own transmitter is keyed - what a real rig delivers when it mutes RX on TX. The
carrier-sense detector (`ChannelBusyDetector`, its `local_rx_blackout` input never wired) learned
those zeros as noise: an own burst longer than the 5 s floor window left only zeros there, the floor
went to 0, the 0 x 2 admission gate refused every real noise sample afterwards, and the channel read
busy until the 25 s relearn, then latched again at the next burst. GUI gate: the sender's threshold
read 0 for 75-95 % of a session (follow off 162/213 one-second samples, on 209/220); every
busy-gated egress waited for its own deadline - an escape-drop MODE_CHANGE retry was held 17 s (QSB,
ITU Good, seed 44), long enough for follow's patience to cross down onto a channel already back.
The receiver (short ACKs) kept a valid floor.

**Fix.** `observeRmsLocked`: an observation under `signal_policy::kDigitalSilenceRms` (one 24-bit
converter step, the one absolute level the receiver may test, INV-RX-LEVEL-001) never enters the
floor window. The busy decision is unchanged (silence reads quiet).

**Tests.** `ChannelBusyDetector` `testDigitalSilenceIsNotNoise`: 2 s of noise, 8 s of digital
silence, noise again -> the threshold is unchanged and the channel reads idle at once (fails without
the fix: the threshold learned the silence). GUI: in the follow entry below (o5/d10 arms).

---

## 2026-11-11 — FIX(mcdpsk): a one-frame resend ends its turn (BUG-MCDPSK-RESEND-NO-TURN-END)

**What was broken.** Every MC-DPSK turn's last frame carries `PHYSICAL_BURST_END` (INV-ACK-TURN-001):
the burst encoder stamps bursts, `flushBurstBuffer` stamps a singleton. A retransmission timeout
with one frame due goes through `transmitFrameBatch`, which sent it through `transmitFrame`
unstamped. The receiver decoded it as frame 1 of a continuing burst ("waiting for data-only
continuation"), sent no ACK, and the sender's next RTO resent it (GUI, 60 s outage with one-frame
fallback bursts: two resends, 22 s each). With 3-frame windows a lone-frame resend was rarer (a
single hole), so the gap stayed hidden.

**Fix.** `Connection::mcDpskTurnEndWireCopy` (one helper for both single-frame paths) stamps the
frame that ends the physical turn: the singleton flush, and the last frame of a timeout batch sent
frame by frame.

**Tests.** `WaveformFollow` `test_mcdpsk_one_frame_resend_ends_its_turn`: an MC-DPSK frame in flight,
wired like the GUI (burst callback), resent by the RTO carries the marker (fails without the fix).

---

## 2026-11-11 — FIX(follow): the way back up is bounded by the burst's own physical evidence (BUG-FOLLOW-DIP-COST, part 2)

**What was broken.** The up-crossing pick (`sessionLadderPick`) read the readings of the burst being
acknowledged (fc837a0) but bounded its fading boost by the decoder's physical ring
(`boundByPhysicalEvidenceDb`: at most the physical mean + 2 dB). That ring holds the last 8 physical
readings of the whole spell, so after a dip it held the dip: GUI, ITU Good dip, seed 44 (3-frame
bursts): two returned bursts reading 10-15 dB were selected at -3.4 and 4.4 dB and stayed on MC-DPSK
(+21 s); seed 42 (one-frame bursts): a returned frame reading 8.8 dB (training 16.4) selected 2.4 dB
= the ring's 0.4 dB + 2. Seeds 45, 46 and 48 show the same.

**Fix.** Each frame's physical SNR (training-span power vs its burst-time noise, the ring's own
reading) rides with its SNR reading: `DecodeResult::physical_snr_db` -> `LoopbackStats` (one copy
helper, `copyDecodeSnrMetrics`; the two leftover duplicates removed) -> the shared protocol binding ->
`setChannelQuality(..., physical_db)` -> `ConnectSnrReading::physical_db`. The pick bounds itself by
the linear mean of the physical readings of the same frames (`ConnectSnrPool::physicalMeanDb` over
the burst span); none carried -> no boost (the raw reading, a lower bound). The connect-time pick
keeps the ring.

**Tests.** `WaveformFollow`: a returned burst with its own physical evidence (16 dB) commands OFDM
although the ring holds the dip (fails with the ring: 2.4 dB, stays); a burst whose own training sat
in the fade (1 dB) stays. The three older return tests now feed each frame's physical reading as the
decoder does. GUI: see the GUI matrix entry above (2026-11-11, after the night's fixes).

---

## 2026-11-11 — FIX(follow): a copy of the crossing ACK is not a candidate while the first OFDM group is on air

**What was broken.** MC-DPSK ACKs are repeated. The copy of the ACK that launched an up-crossing
arrives ~0.1 s after it, while the sender's first OFDM group is queued or on air, so it cannot answer
that group (half-duplex). The generic path read it as a turn boundary and queued a second group
behind the first; the receiver ACKed at the first group's end and keyed over the second's head (GUI,
ITU Good dip, seed 44: 3/4 frames of the second group). Consuming the copy in `onToneBurstAck` (the
first try, like the startup-probe launch rule) was worse: the monitor disarms on the detection it
delivers, so the first group's real ACK went unheard and the crossing was abandoned at its probation
deadline (seed 42: 335 s vs 235 s).

**Fix.** `isToneBurstAckCandidatePlausible` (the acceptance predicate the monitor consults before it
commits and disarms) rejects a payload equal to the launching ACK's (group_seq, mask) while the
crossing is on probation and the sender's last data burst is still on air by the air schedule
(`last_data_burst_end_`). The monitor keeps listening; after the air end the same payload is the
ARQ's call again.

**Tests.** `WaveformFollow`: the copy is not a candidate while the group is on air, the group's own
ACK still is, and after the air end the copy gets the ARQ's own verdict (the first check fails
without the rule). GUI: with part 2, below.

---

## 2026-11-11 — FIX(follow): a fallback MC-DPSK spell starts with one-frame bursts (BUG-FOLLOW-DIP-COST, part 1)

**What was costing.** Paired dips (ITU Good 20 -> 0 -> 20 dB, 6 seeds): with follow on, OFDM resumed
8-27 s (mean 19.8 s) later than with follow off once the channel returned - the whole measured dip
cost (+19.7 s). The way back up rides the ACK of the first MC-DPSK burst that starts after the
return; a 3-frame DBPSK burst is 16 s on air, while follow-off OFDM resends at half an RTO.

**Change.**
- A fallback spell (crossed down from an OFDM link that was delivering) sends one frame per burst
  until it outlives `followFallbackSmallWindowMs`, then the full window. Derivation: with bursts of B
  and a cycle C = B + ACK + guards, a return at a uniform instant of the cycle waits C/2 for the next
  burst start, then B + ACK, so E = C/2 + B + ack and W-frame bursts return 1.5 x (W - 1) x frame
  later (16 s for DBPSK, W = 3). One frame costs r_m(W) - r_m(1) per second of spell (DBPSK: 1.7
  B/s). Break-even ~33 min for a link that delivered 207 B/s, a tenth of that for 20.7 B/s, zero for a
  link that delivered nothing.
- Transmit side only: `SelectiveRepeatARQ::setTxInFlightCap` caps the frames this end puts in flight;
  the receive window stays the window. The burst length is the sender's choice, and the receiver
  acknowledges at the burst's marked last frame (PHYSICAL_BURST_END) whatever its length. A shrunken
  receive window would have rejected frames 2-3 after a lost frame 1, or ACKed mid-burst, whenever
  the two ends' spells aged differently (they start at different times: the sender crosses on its
  own evidence, the receiver on the first MC-DPSK frame it decodes).
- The up-crossing pick reads the burst being acknowledged: readings younger than this end's previous
  burst verdict minus one ACK airtime (`mcDpskBurstSpanMs`, on the pool's clock), capped at the
  window span. The window span (3 frames + ACK + hold, ~24 s) still held the dip's last two one-frame
  bursts (a cycle is ~8.5 s), and the return read the fade again.

**Tests.** `ConnectionPolicy` 539/539 (break-even: 20-45 min for a delivering link, scales with what
OFDM delivered, zero for nothing delivered or a one-frame window). `WaveformFollow` 94/94: a
delivering link's spell caps transmit at one frame with the receive window whole and lifts the cap
after the break-even; a link that never delivered is not capped; the first clean one-frame burst
after three acknowledged fade bursts commands OFDM at 8PSK R2/3 or above (fails with the window
span: the fade's readings drag the pick to MC-DPSK). Dev tree ctest 111/111. GUI: see the GUI matrix entry above (2026-11-11, after the night's fixes).

---

## 2026-11-11 — DEFAULT: waveform follow on, as dual-listen (ULTRA_WAVEFORM_FOLLOW unset = 2)

**Decision.** Follow with dual-listen receivers is the default; `ULTRA_WAVEFORM_FOLLOW=0` turns it off,
`=1` keeps crossing by agreement for A/B (REMOVAL_BACKLOG). Same setting on both stations.

**Evidence** (GUI gate: two real stations over OTASim, ITU Good unless noted, CFO 7.3 Hz, half-duplex
radios; dual-listen with the landing fix, fc837a0, unless noted; seconds, file CRC-verified):

| Scenario | Dual-listen | Follow off | |
|---|---|---|---|
| Step-up 0 -> 20 dB at 60-70 s, 4 KB (s43/s45/s46) | 112 / 110 / 109 | 366 / 364 / 364 | 3.3x faster |
| AWGN ramp -3 -> 20 dB over 2 min, 20 KB (s44) | 154 PASS | FAIL (stuck on MC-DPSK) | |
| AWGN ramp 20 -> 0 dB over 2 min, 30 KB (s44) | 860 PASS | FAIL (stuck on OFDM) | |
| Drop 20 -> 0 dB at 27 s and stay, 8 KB (s44) | 7.7 KB delivered at the 1200 s cap, steadily | FAIL, nothing after the drop | |
| Dip 20 -> 0 -> 20 dB (118 s at 0 dB), 20 KB, 6 seeds | 237.7 mean | 218.0 mean | +9.0 % (BUG-FOLLOW-DIP-COST) |
| QSB, 40 s dips to 2 dB every 90 s, 30 KB | 352 / 322 / 357 (s44/s45/s46) | 312 / 331 / 334 | +5.5 % |
| Total outage 60 s (s44/s45) | 184 / 189 | 160 / 160 | +17 % |
| Total outage 240 s (s44) | 358 | 339 | +5.6 % |
| Steady AWGN 20 / Good 20 / Good 0 dB | 59 / 54 / 200 | 59 / 55 / 188-299 | nothing crosses |

Every dual-listen run passed or, in the drop cell, was still delivering at the cap; none stalled or
left the stations on different waveforms. The cost is on temporary dips: crossing to MC-DPSK (a few
percent of OFDM's rate) and back costs about one MC-DPSK burst plus OFDM's fresh ladder state
(BUG-FOLLOW-DIP-COST, open): +9 % on a two-minute dip, +5.5 % on QSB, +6..+17 % on total outages
(where MC-DPSK cannot help either). What it buys is the session moving with the band: a session that
connected weak climbs to OFDM, one that connected strong survives the band closing.

**Tests.** `WaveformFollow` checks the default is dual-listen and pins off with `=0`;
`DualListenEngine`'s control pins `=0`. Dev tree ctest 111/111 with the new default.

---

## 2026-11-11 — FIX(follow): the way back up reads the burst being acknowledged, not the fade

**What was broken.** Dual-listen, ITU Good 20 -> 0 -> 20 dB dip, 6 seeds: 233-263 s against 207-224 s
without follow. Every return from the fade landed below the rung OFDM had before it - QPSK R1/4..R2/3
at selection SNRs of 6.9-13.6 dB with the channel back at 20 dB (before the fade: 8PSK R2/3 or QPSK
R3/4) - and the ladder then climbed for about three groups. `sessionLadderPick` averaged the whole
MC-DPSK spell's readings: the fade's own (-5..+1 dB) dragged the returned channel's (~14 dB data-aided
on Good) down.

**Fix.** The up-crossing pick reads only the burst its ACK closes (the pool's readings younger than one
MC-DPSK burst at the session's geometry: window x frame + ACK + hold, `mcDpskBurstSpanMs`). The
question is what the channel carries now; the one-burst gate and its backoff guard against a burst
caught at a fade crest.

**Tests.** `WaveformFollow` 85/85: `test_waveform_follow_return_reads_the_latest_burst` - a spell with
fade readings, then the returned channel's burst - lands on 8PSK R2/3; without the fix it lands on
QPSK R1/2 ("the return lands where the returned channel says"). Dev tree ctest 111/111. GUI dip
cells re-measured in the next entry.

---

## 2026-11-11 — GUI check: the mid-burst ACK fix with follow off, and dual-listen's plumbing with the knob off

The GUI check BUG-MCDPSK-MID-BURST-ACK-SCORED's entry left queued: HEAD (709970c), follow off, one
seed per cell, half-duplex radios, CFO 7.3 Hz, against the half-duplex baseline taken before the fix:

| Cell (MC-DPSK, 1 KB) | Before | HEAD |
|---|---|---|
| ITU Good 0 dB, seed 43 | 201 s, ends DBPSK | 188 s, ends DQPSK |
| ITU Good 0 dB, seed 44 | 289 s, DBPSK | 299 s, DQPSK |
| AWGN -6 dB, seed 42 | 442 s | 382 s |
| AWGN 0 dB, seed 42 | 131 s | 130 s |

The constellation controller no longer scores duplicates' re-ACKs as losses, so it reaches DQPSK where
it did not: -7 % over the three lossy cells (single seeds; seed 44's +3 % is inside that cell's spread,
194-349 s over earlier runs). OFDM with the dual-listen plumbing and the knob off: AWGN 20 dB 59 s,
ITU Good 20 dB 55 s (earlier runs 51-59 and 46-55): unchanged.

---

## 2026-11-11 — FIX(follow): a crossing supersedes a pending MODE_CHANGE (BUG-FOLLOW-MODE-CHANGE-STRADDLE)

**What was broken.** The first dual-listen matrix run (ITU Good 20 -> 0 -> 20 dB, seed 44) took 5+
minutes where the smoke run took 224 s. While the sender waited out its 60 s of patience on the dead
OFDM link, the collapse escape asked for a lower OFDM rung by MODE_CHANGE; it could not get through and
kept retrying. The crossing to MC-DPSK did not cancel it, so its next retry went out on MC-DPSK; the
receiver's listener decoded it (a control frame: delivered, rightly no waveform switch) and
acknowledged; the sender committed it and its connection was back on OFDM QPSK while its modem stayed
on MC-DPSK. The receiver followed 158 s later.

**Fix.** `applyWaveformCrossing` drops a pending MODE_CHANGE (it describes a data mode of the waveform
being left), releasing its suspended timeout intents as a given-up MODE_CHANGE does; the crossing then
re-cuts the window. Fail-safe: `applyDataMode` notices a change that moves a follow session across
waveforms outside a crossing, logs it as an error and fires the modem's crossing callback, so
connection and modem cannot split silently.

**Tests.** `WaveformFollow` 83/83 (`test_waveform_follow_crossing_supersedes_mode_change`: the crossing
clears the pending MODE_CHANGE; an out-of-crossing waveform change reaches the modem). The dual-listen
matrix was restarted on this build.

---

## 2026-11-11 — FEAT(follow): dual-listen - the receiver hears both waveforms (ULTRA_WAVEFORM_FOLLOW=2)

**What was wrong with following by agreement.** Waveform follow (previous entry) switches a session
between MC-DPSK and OFDM by agreement over the link that is failing: a command that must get through,
a timeout when it does not, a probation, a fallback - each a guess about time. Measured: dips +7.6 %
over 4 seeds; one 40 s QSB dip left the stations on different waveforms for 78 s.

**What changed** (docs/DUAL_LISTEN_DESIGN_2026_11_11.md, INV-DUAL-LISTEN-001; knob value
`ULTRA_WAVEFORM_FOLLOW=2`, default off, same on both stations).
- `ModemEngine` owns its receive decoders through `RxDecoderPair`: a primary (the session's
  waveform; every existing `streaming_decoder_->` call means it) and, while a wideband session is
  connected, a listener on the other waveform. Both are fed the same audio, each on a decode thread
  bound to its object. A crossing flips which is primary (`setWaveformMode`); neither is rebuilt, so
  neither loses sync, CFO, clock-drift or warm state. Knob off: one decoder, unchanged behaviour.
- The MC-DPSK chirp and the OFDM anchor chirp are identical, so each decoder locks on the other's
  bursts and fails them. A listener therefore reports only what decoded; every failure report
  (MC-DPSK frame lost, anchored burst without a group, outcome unknown, descriptor, data sync, PING,
  decode diagnostics) comes from the primary (`wireDecoderRoleCallbacks`).
- Before a listener's DATA frame or group is delivered, the engine reports its waveform
  (`setRxWaveformObservedCallback` -> `Connection::noteRxWaveform`): the connection crosses to it
  (the commanded rung, or the floor; DBPSK down) and the decoders flip, then the frame is processed.
  A control frame on the other waveform is delivered without moving the session.
- The receiver only commands: up on one clean MC-DPSK burst whose fresh readings name OFDM (an ACK
  repeat carries the same command - the constellation word there would have sent a crossed sender
  straight back down), down on empty groups at the floor (withdrawn when a group delivers). It never
  switches on its own: no receiver probation, revert window or silence crossing. MC-DPSK arriving
  again after an up command = the crossing did not happen: the run doubles.
- Shared: tone-ACK monitor armed on the primary (either decoder's monitor reports), the
  listen-before-ACK air-end gate takes the larger of the two, the TX echo clear follows each decoder's
  own waveform.

- Fixed on the way (both follow modes): the sender's down-crossing read its evidence floor ("two
  timeout rounds without an ACK") from `zero_progress_rounds_`, which the collapse escapes consume;
  the crossing time then depended on when an escape last fired (GUI dip, seed 44: crossed after
  113 s of silence instead of the 60 s patience, 10 s before the channel came back). Follow keeps its
  own count (`follow_silent_rounds_`).

**Tests.** `DualListenEngine` (new): a sender crosses down (ROBUST_MID, compact frames) and sends a
DATA frame, crosses up and sends another; a receiver connected on OFDM with dual-listen delivers both,
each after its waveform report and on a receiver already switched; the control receiver without
dual-listen misses the MC-DPSK frame. `WaveformFollow` 80/80 (13 dual-listen checks: commands without
switching, repeat ACK, follows what arrives on the commanded rung, holds after two groups, down
command withdrawn by a delivering group, two minutes of silence move nothing, a missed up-crossing
backs off). Dev tree ctest 111/111.

GUI gate (ITU Good, CFO 7.3 Hz, half-duplex), first runs: step-up 0 -> 20 dB (seed 45) 110 s
(agreement follow 109, off 364): the receiver commanded 8PSK R2/3 and stayed on MC-DPSK, the sender
crossed, the receiver's OFDM listener decoded the first burst and the receiver followed - no
probation, no revert. Two-minute dip 20 -> 0 -> 20 dB (seed 44) 224 s (agreement 244, off 219): one
crossing down, one up, each followed on arrival. The scenario matrix (dips x4 seeds, QSB, step-ups,
steady, a channel that drops and stays down, outages, ramps) is recorded in the next entry.

---

## 2026-11-11 — FEAT(follow): a session crosses between MC-DPSK and OFDM as the channel moves (ULTRA_WAVEFORM_FOLLOW)

**What was missing.** The waveform was chosen once, at connect. A session that connected weak stayed
in MC-DPSK when the channel came up (GUI gate, AWGN -3 -> 20 dB at 70 s, 4 KB: 364 s at ~100 bps
where OFDM carries 1.2-2.6 kbps). A session that connected strong stayed in OFDM when the channel
went down: at 0 dB the sender sat at 16QAM, its fall-back MODE_CHANGE (an OFDM control frame) never
got through, and nothing moved until the channel returned (ITU Good 20 -> 0 dB at 27 s, 8 KB, seed
42: FAIL at the 600 s limit; with follow 620 s PASS).

**What changed** (design: docs/WAVEFORM_FOLLOW_DESIGN_2026_11_11.md, INV-FOLLOW-001; knob
`ULTRA_WAVEFORM_FOLLOW`, default OFF, same on both stations, read once per Connection).
- One session ladder in the tone ACK's 5-bit rung word: 1..10 the OFDM rungs, 11/12 MC-DPSK
  DBPSK/DQPSK (MC-DPSK was 1/2: wire change). The receiver commands a crossing like it commands a
  constellation; it crosses on the next tick, the sender when it reads the ACK. No exchange.
- `Connection::applyWaveformCrossing`: `applyDataMode` with the target rung (unacked frames re-cut
  under a new move-epoch), fresh OFDM controllers on the way up (`resetOfdmLadderState`, extracted
  from `enterConnected`), then the modem through a new crossing callback that switches the waveform
  BEFORE the data mode (`ModemEngine::crossConnectedWaveform`, wired in the shared GUI/TNC binding).
  `StreamingDecoder::setMode` to a non-OFDM mode now cancels a queued connected-OFDM reconfiguration,
  which would otherwise put the decoder back into OFDM after the switch.
- Up: after each clean MC-DPSK burst the receiver runs the connect pick on the readings of the
  current MC-DPSK spell (`sessionLadderPick`); OFDM named on one clean burst -> command that rung
  (`UpCrossingGate`: a late crossing forgoes ~2 KB per MC-DPSK cycle, a failed one costs ~70-190
  bytes; a failed crossing doubles the run, cap 8x; two delivering OFDM groups hold it).
  Probation until the first OFDM burst: the receiver reverts if none shows within
  `upCrossingRevertMs` (~11 s: its slowest ACK + lead-in + anchor/descriptor/first frame + two
  search windows) or commands MC-DPSK if the first group delivers nothing; the sender returns on its
  first timeout. A crossing that never held (two delivering groups) doubles the run (cap 8x).
- Down, when: a link that was delivering waits min(T*, 60 s) of silence first. MC-DPSK carries a few
  percent of OFDM and returning costs ~27 s at 8PSK R2/3, so ski rental's T* = tau x r_o / r_m runs to
  minutes; 60 s is the operator's patience (OFDM-killing fades last ~1 s on ITU Good, slow QSB troughs
  tens of seconds; a band silent for a minute has changed). A link whose OFDM delivered nothing crosses
  on the evidence alone. Measured before (crossing after 25-40 s): 40 s QSB dips +17..+30 %, a
  two-minute fade +6..+17 %.
- Down, how: the receiver commands MC-DPSK after two empty groups when the ladder is at the floor or did
  not step down; the sender crosses after two timeouts without progress at one rung (the collapse
  escape's evidence, polled before the escapes, which it replaces); a receiver that decodes nothing
  of an incoming object (a file, or a payload partly reassembled - the TNC path) for 1.5 rounds
  (~25 s) crosses by itself, ahead of the sender; an idle peer's silence moves nothing. Target: DBPSK at
  the standard geometry; the constellation change lifts it to DQPSK.
- Fixed on the way (all found by GUI runs): the initiator never learns the responder's capabilities
  (not in CONNECT_ACK), so a remote-capability check made it refuse every crossing - each end now
  checks only its own; the revert window was the OFDM ACK timeout (45 s), missing the sender's
  MC-DPSK resend; and the up-crossing decided on stale evidence (BUG-FOLLOW-STALE-EVIDENCE): in a
  20 -> 0 -> 20 dB fade (ITU Good, seed 44) the receiver read the fade at -5..+1 dB, but the pool
  still held the 20 dB handshake reading and the physical cap was made of pre-fade frames, so the
  fading basis (+11 dB at low readings) selected 9.5-13 dB and commanded OFDM into the fade: a failed
  probation, a doubled run, OFDM > MC-DPSK > OFDM > MC-DPSK > OFDM for one fade. A down-crossing now
  clears the pool and the physical measurement on both ends and restarts the decoder's ring.

- Follow requires the receiver authority (`ULTRA_RX_RATE_AUTHORITY`, default on): its commands are
  the authority's rung bits, and the sender ends its probation in the authority's ACK branch. Its
  tests moved to their own binary, `WaveformFollow`, at the production defaults (ConnectionAdaptive
  pins the authority off, so they had been running a configuration follow cannot work in).

**Tests.** `WaveformFollow` 67/67 (production defaults and `ULTRA_FAST=0`): crossings switch the modem
first and land on the commanded rung (up: 8PSK R2/3; down: DBPSK 3 cw, 8 carriers, 1024 sps); knob off
is inert; one clean burst at 22 dB commands up, the receiver crosses on the next tick, reverts after
the window and needs two bursts the next time; the first OFDM group settles probation; two delivering
groups reset the backoff; empty groups command down only when the ladder is stuck or at the floor;
after a down-crossing a -1 dB fade never commands OFDM whatever the pre-fade measurement, and the
returned channel does; receiver silence moves the session only with an incoming object; duplicates'
re-ACKs between clean bursts leave the run intact, a hole restarts it; a link that was delivering
rides out silence and empty groups past the 25 s evidence floor and crosses at min(T*, 60 s); the
sender waits the same way, at once on a link that never delivered. Each of the four fixes above has a
check that fails without it. `ConnectionPolicy` 536/536 (word codec, gate, revert window, return cost,
T*). Dev tree ctest 110/110.

GUI gate (ITU Good unless noted, CFO 7.3 Hz, half-duplex radios; follow on vs off, same build):

| Scenario (follow on / off, s) | seed 42 | 43 | 44 | 45 | 46 |
|---|---|---|---|---|---|
| Step up, AWGN -3 -> 20 dB at 70 s, 4 KB (2-burst run) | 115 / 364 | | | | |
| Step up, ITU Good -3 -> 20 dB at 70 s, 4 KB (2-burst run) | | | 145 / 416 | | |
| Step up, ITU Good 0 -> 20 dB at 70 s, 4 KB (1-burst run) | | 169 / pending | | | |
| Dip 20 -> 0 -> 20 dB (32-150 s), 20 KB (1-burst run, 25-40 s fallback) | 231 / 218 | | 244 / 219 | 216 / 224 | 243 / 207 |
| QSB, 40 s dips to 2 dB every 90 s, 30 KB (60 s patience) | | | 410 / 312 | 308 / pending | |
| Drop 20 -> 0 dB at 27 s and stay, 8 KB | 620 PASS / FAIL | | | | |
| Steady AWGN 20 / Good 20 / Good 0 (no crossing fires) | 51 / 46 / 131 | | 59 / 54 / 174 | | |

What the dips and QSB show is the design's limit, not a tuning problem. A switch needs both stations
to agree over the link that is failing: the receiver crossed after 37.6 s of silence in a 40 s QSB
dip (its wait sized from the configured 45 s window timeout; rounds time out at 15-23 s) while the
sender waited 113 s - 78 s with each station on a waveform the other was not listening for. MC-DPSK
carries a few percent of OFDM, so every such loss shows. Hence default OFF and the next step below.

**Next (2026-11-11, decided with the operator):** dual-listen - the receiver decodes either waveform at
any time, so the sender picks the waveform per burst from the last ACK. No agreement over a failing
link, no probation, no slow climb back; this entry's coordination machinery is the stepping stone.

---

## 2026-11-11 — FIX(mcdpsk): an ACK in the middle of a burst is no burst verdict (BUG-MCDPSK-MID-BURST-ACK-SCORED)

**What was broken.** The MC-DPSK receiver's burst controllers (the DBPSK/DQPSK constellation command,
and with waveform follow the up-crossing gate) score each burst clean or lossy. They were fed from every
tone ACK the receiver raised, and every ACK that did not close the physical turn counted as a loss -
including the re-ACKs of duplicates and the out-of-order SACKs a burst raises in its middle. After a
fade (GUI, ITU Good 20 -> 0 -> 20 dB, seed 44) the sender had not heard the fade's ACKs, resent its
window whole, and the receiver re-ACKed each duplicate: frames decoded at 12-14 dB were scored as
losses, restarting the constellation controller's clean run and the up-crossing run. A frame that is
actually lost already reaches the controllers on its own path (`noteRxMcDpskFrameLost`).

**Fix.** `mcDpskRungCommandForAck` observes a burst only from the ACK that closes the turn (clean
when no hole is left) or from an ACK that reports a hole; a mid-burst ACK with no hole carries the
standing command and scores nothing.

**Tests.** `WaveformFollow` `test_waveform_follow_mid_burst_acks_are_no_verdict`: two duplicate re-ACKs
between two clean bursts leave a run of 2 intact (fails without the fix: "mid-burst re-ACKs did not
reset the run"); a hole-bearing ACK still restarts it. GUI check with follow off (lossy MC-DPSK
cells against the half-duplex baseline): queued with this commit, recorded in the next entry.

---

## 2026-11-11 — FIX(mcdpsk): the training SNR put back the dial offset it was missing (BUG-MCDPSK-TRAINING-SNR-CFO)

**What was broken.** Every MC-DPSK frame logs two in-band SNR estimates. In the GUI gate (CFO 7.3 Hz)
the training estimate read -2.4 dB on every frame at AWGN 20 dB (data-aided 21.3), -4.4 at AWGN 0,
-5.7 at -3, -7.5 at -6. A failed frame routes the training value as the session SNR. Since 2026-11-08
the correlator (`demodulateOneSymbol`) removes the CFO with a phase continuous from the frame origin,
so the per-carrier channel estimates are CFO-free; `updateTrainingSNREstimate` still rebuilt the
training waveform at the nominal carrier frequencies and subtracted it from samples that carry the
offset. At 7.3 Hz (1 rad per symbol) the rebuilt waveform has the right power and almost none of the
right phase: residual ~1.9x the signal, the -2.4 dB ceiling. `MCDPSKSnrCalibration` ran at 0 Hz only.

**Fix.** The model re-applies the correlator's CFO phase (same origin, same continuous phase).
INV-CFO-004 gains the corollary: anything rebuilt from the correlator's outputs re-applies what it
removed.

**Tests.** `MCDPSKSnrCalibration` gains a CFO-invariance gate (AWGN, 5 seeds; 0, 0.01, +7.3, -23.5 Hz
through OTASim's streaming shifter): each estimate within 1 dB of 0 Hz over 6-12 dB. Without the fix
it fails 10 of 10 offset points (training -3.0 / -2.5 at 6 / 12 dB, +7.3 Hz); with it, 5.8 / 11.8
(0 Hz: 5.8 / 11.9). Rows 18-30 dB are printed, not gated: there both estimators still drift with the
channel (BUG-MCDPSK-SNR-HIGH-SNR-MODEL, open: training at -23.5 Hz 20.2 dB at 24; data-aided +1.1 dB
from the shifter's band-limiting alone). Dev tree ctest 110/110. GUI: the gate tree is busy with the follow batch; checked on its first run after it.

---

## 2026-11-11 — FIX(mcdpsk): a compact MC-DPSK burst holds every ACK until it ends

**What was broken.** The GUI never keys an ACK while the burst it answers is still arriving: the
decoder publishes the burst's air end (F176) and the ACK waits for it. Only OFDM published one (from
its descriptor; F227 patched around it for ACK repeats only). In an MC-DPSK session an ACK the
protocol raises mid-burst - a re-ACK for a frame below the window, a hole - waited at most 2.5 s
("no 0 ms of burst still arriving") and then keyed over the sender's remaining frames: on a rig it
is unheard and blanks the receiver's own reception of the next frame.

**Fix.** Compact frames have a fixed length and a burst holds at most the sender's window, so
`publishMcDpskCompactAirEnd` publishes the burst's latest possible end before each frame reaches the
protocol (`frame_end + frames_left x frame_length`), and clears it on the end-of-turn frame, at the
window's last frame and when the burst ends. Held ACKs are dropped at their deadline while the burst
is still arriving; the end-of-turn frame's synchronous ACK carries the cumulative state.
The window bound matters: the first frame's look-ahead covers a whole frame at the slowest
constellation, so a DQPSK burst's second frame is already buffered when its first decodes.

**Tests.** `StreamingMCDPSK`: in a compact DBPSK burst and in a DQPSK burst at a DBPSK receiver, the
air time still to come is positive when frames 1 and 2 reach the protocol and zero at frame 3 (the
window's last). GUI gate (half-duplex, the runs in the entry above): a mid-burst ACK now waits for
the burst's remaining air time - "deferring up to 10826 ms (decoder RX evidence; 10326 ms of burst
still arriving)" - where before it keyed after 2.5 s ("no 0 ms of burst still arriving"). Both arms
of that comparison carry the gate, so its own share of the time is not separated.

---

## 2026-11-11 — FIX(sim): every simulated station is a half-duplex radio again

**What was broken.** OTASim's server is the medium and carries every signal at once; half-duplex is a
property of each radio and lived in the client-side radio model (`SimulatedStation`'s PTT state
machine, 2026-05-19). That model was retired with `cli_simulator` on 2026-05-30 and the GUI's OTASim
path never had one: a keyed GUI station kept receiving its peer. Found from a failed run (ITU Good
-3 -> 20 dB, waveform follow on): the receiver re-acknowledged duplicate frames in the middle of the
sender's 17 s MC-DPSK burst, the sender HEARD those ACKs while transmitting and queued its next
burst behind the one still playing, and its ACK window - armed when the burst was queued, not when
it aired - closed before the real end-of-turn ACK arrived: 72 timeouts, FAIL. On a rig none of it
can happen: a keyed transceiver hears nothing, and the receiver's own ACK blanks its reception.

**Fix.** `SessionConfig::half_duplex_radios` (default on). Stations stream audio continuously (zeros
when idle), so the PTT is read from each station's own transmitted content, as the modem keys it:
down `ptt_lead_ms` = 150 before its first non-zero sample, up `ptt_tail_ms` = 50 after its last, then
`tr_recovery_ms` = 20 more (T/R relay + receiver recovery; rigs 5-30 ms). The station's received
audio is zero meanwhile; the medium still carries its signal to everyone else and the channel model
keeps running. Both TX paths: the paced queue and the audio plane's scheduled blocks, which the GUI
uses (the lead looks ahead into audio already scheduled). `ota_simulator --lobby-full-duplex` /
`gui_qso_scenario.sh --full-duplex` restore the old behaviour for A/B.

A first version keyed only on the per-tick TX queue; the GUI's audio plane schedules its blocks
straight into the mixer, so it never blanked a GUI station (server log: ALPHA heard audio in 19 358 of
19 790 keyed ticks). Its A/B (ITU Good 0 dB 349 s vs 194 s) measured run-to-run spread, not
half-duplex, and is void.

**Tests.** `SessionHalfDuplexBlackout`: queued TX (deaf while keyed + tail + recovery, across tick
boundaries, the others hear it) and scheduled TX (deaf from 150 ms before a burst to 70 ms after);
the full-duplex medium assertion kept with the flag off. End to end, the server log (new
`check` of every keyed tick): ALPHA heard nothing in 0 of 14 238 / 23 298 / 17 612 keyed ticks;
BRAVO in at most 1 tick per run (a burst whose first audio arrives just in time for the look-ahead).
GUI gate, current build, waveform follow off, one seed per cell:

| Cell (MC-DPSK, 1 KB) | Half-duplex | Full-duplex (old) |
|---|---|---|
| AWGN 0 dB, seed 42 | 131 s, 0 timeouts | 131 s, 0 |
| ITU Good 0 dB, seed 43 | 201 s, 3 timeouts | 194 s, 3 |
| ITU Good 0 dB, seed 44 | 289 s, 9 | 253 s, 9 |
| AWGN -6 dB, seed 42 | 442 s, 18 | 396 s, 12 |

The full-duplex gate flattered lossy MC-DPSK by 4-14 % on these cells; GUI-gate numbers from
2026-05-30 to 2026-11-11 that depend on ACK timing should be re-measured before they are relied on.

---

## 2026-11-11 — FIX(sync): chirps ramp in and out (the full-width lines on the waterfall)

**What was broken.** Operator report with a waterfall screenshot: the dual-chirp anchor "overlaps" and
"isn't smooth". Measured on the transmitted audio (`ultra ptx`, ModemEngine's TX path, new
`tools/tx_spectrum.py`):
- Timing is right: up-chirp 500 ms, 100 ms of silence, down-chirp 500 ms, 100 ms, then the frame. A
  waterfall row is 2048 samples (43 ms), so the 100 ms gap shows as two or three rows next to bright
  chirp ends - the apparent overlap.
- The lines are real. Every chirp switched to full level at its first sample (RMS of the first
  millisecond 0.374 against 0.345 steady) and off at its last: a hard on/off is a broadband click in
  any spectrogram row that contains it, -19 to -25 dB against the chirp in the edge row, the
  full-width horizontal lines at each chirp's start and end. The averaged spectrum hides it (-76 dB:
  one click per 500 ms); one waterfall row does not.

**Fix.** `ChirpConfig::edge_ramp_ms` = 10: a raised-cosine ramp at both ends of every chirp, on the
transmitted chirp and on the receiver's matched-filter templates alike (one place, `ChirpSync`,
serves MC-DPSK, OFDM, narrowband and the short anchor). Measured edge-row splatter by ramp length:
none -29/-25 dB, 2 ms no change (under one cycle at 300 Hz), 5 ms -49, 10 ms -51 (0.11 dB of chirp
energy), 20 ms -52.5 (0.22 dB).

**Still open** (BUG-TX-SPLATTER-SYMBOL-EDGES): the data symbols. MC-DPSK switches phase at every
symbol boundary with no pulse shaping (worst splatter bin -20 dB vs in-band), OFDM symbols are not
windowed (-20 dB).

**Tests.** Dev tree ctest 109/109 (chirp detection, CFO, MC-DPSK and OFDM sync against tapered chirps).
`tools/tx_spectrum.py` on `ultra ptx` OFDM: chirp edge rows -19/-25 -> -50/-52 dB, first/last
millisecond RMS 0.374 -> 0.006. GUI gate, every run on the ramp build (one seed each, against the same cells before the ramp):
AWGN 20 dB OFDM 4 KB 1230 / 1220 bps (was 1230); ITU Good 20 dB 1530 bps (was 1530); AWGN 0 dB
MC-DPSK 1 KB 131 s (was 131); AWGN -6 dB PASS 385-452 s (was 451); ITU Good 0 dB PASS (194-349 s
over three runs of seed 43: that cell's run-to-run spread, not the ramp). Detection, CFO and the
first-frame paths unchanged.

---

## 2026-11-11 — RETRACTED: "compact frames report the session's SNR again" (a5f7bee)

That entry claimed compact MC-DPSK frames reported `SYNC_QUALITY` and froze the session's SNR. They
did not: both compact delivery paths (`deliverMcDpskCompactFirstFrame`, `continueMCDPSKCompactBurst`)
already called `populateDecodeMetrics` before delivering, so every frame reported `MCDPSK_IN_BAND`.
The claim came from reading `makeMcDpskCompactResult` alone. The added call made each frame's
metrics run twice (its physical-SNR sample entered the ring twice) and is removed again. The test
check that came with it stays: `StreamingMCDPSK` compact bursts require every decoded frame to
report `MCDPSK_IN_BAND` with a finite SNR - true before and after.

---

## 2026-11-11 — FEAT(sim): a channel whose SNR changes during the session (`--snr-profile`)

**What was missing.** The OTASim SNR was fixed for a whole run (`SetChannel` rebuilds the channel and
resets its fading state), so no test could show what a session does when the channel comes up or goes
down under it, the everyday case on HF (QSB, a band opening or closing).

**What changed.** `SnrProfileChannelModel` (`ota_channel_core/models`) scales the signal each receiver
hears by 10^((profile(t) - snr_db)/20) after the sender's PA and before fading and noise: the noise
floor stays put and the signal rises and falls, in both directions. The profile is piecewise linear in
dB between `T:DB` points and holds its end values; t is the channel sample index since the session's
first transmitted sample, so any chunking gives the same output. `ota_simulator serve
--lobby-snr-profile` and `gui_qso_scenario.sh --snr-profile` (which sets `--snr-db` to the profile's
maximum, so the scale never exceeds 1; `SNR_PROFILE` in summary.env). No profile = no wrapper
(byte-identical).

**Tests.** `ChannelCoreModels` `checkSnrProfile`: parser (rejects decreasing times, out-of-range dB,
malformed items), interpolation, the exact scale at five instants, identical output processed whole or
in 1000-sample chunks, and over AWGN the same noise with and without the profile. Baselines on the GUI
gate (AWGN, seed 42, CFO 7.3 Hz) for the waveform-follow work:

| Profile | File | Result |
|---|---|---|
| `0:-3,60:-3,70:20` (up) | 4 KB | PASS 364 s, stays MC-DPSK DQPSK (~100 bps) with 20 dB available |
| `0:20,30:20,32:0,150:0,152:20` (2 min out) | 30 KB | PASS 217 s: OFDM moves nothing for the 2 minutes (16 timeouts), then resumes |
| `0:20,40:20,45:0` (down) | 6 KB | PASS 45 s: OFDM climbed to 32QAM R2/3 and finished before the drop |

---

## 2026-11-11 — FEAT(mcdpsk): compact single-codeword DATA frames in sessions; up-steps need margin

**What was slow.** An MC-DPSK DATA frame was a chain of 648-bit LDPC codewords with a 17-byte
header in the first, a 2-byte marker on each other and a 2-byte CRC: a 3-codeword DBPSK frame
carried 37 bytes of file data out of 61. Its length was known only from its first codeword, so one
failed frame also lost every frame after it in the burst, and with no frame left to end the turn the
sender waited out its timeout. And the receiver's up-step probed DQPSK blindly: on weak channels
(AWGN -6 dB, ITU Good 0 dB) every probe failed and cost a burst plus a timeout.

**What changed.**
- Compact frames (`ULTRA_MCDPSK_COMPACT_FRAME`, default ON, both stations): in a connected MC-DPSK
  session every DATA frame is one turbo codeword of the session's codewords x 648 air bits
  (`protocol/mcdpsk_frame`, committed earlier), 52 payload bytes in 3 codewords. The protocol cuts
  chunks to that capacity (`currentDataPayloadCapacity`); the connection hands the modem the session's
  addresses on CONNECTED (`setSessionAddressesCallback` -> `ModemEngine::setMcDpskSessionAddresses`),
  which seed the frame CRC and let the receiver rebuild the v2 frame.
- Receiver: the first-frame look-ahead covers one whole frame at DBPSK
  (`MCDPSKWaveform::getSamplesForCWCountAtSlowest`); the first frame is decoded as a compact frame at
  the configured constellation, then the other one (`decodeMcDpskCompactFirstFrame`), else the v2
  path takes it (control frames). The burst continues frame by frame at fixed positions
  (`continueMCDPSKCompactBurst`) PAST a failed frame, up to the sender's window, and stops at an
  end-of-turn frame or a window that reads as the burst's own noise; after trailing failures the chirp
  search resumes at the first failed position (bursts are queued back to back). A decoded MC-DPSK
  frame now advances by its own span, not the look-ahead's.
- Up-step evidence: for each burst whose first frame decoded at DBPSK the receiver re-decodes that
  frame with three times the measured in-band noise added (`mcDpskUpperRungMarginTest`: DQPSK halves
  the phase decision distance, so it sees what DBPSK sees at a quarter of the SNR, 6.02 dB; the noise
  rides the real faded signal). The controller counts a clean burst toward a probe only with that
  margin (`McDpskRateController::observe(rung, clean, upper_margin)`); with v2 frames no test runs and
  the clean run alone decides, as before.
- Docs: INV-MCDPSK-FRAME-001, map rows, CLAUDE.md Mode 1.

**Tests.** ctest 116/116. `StreamingMCDPSK`: a compact 3-frame burst; the same with the middle frame
replaced by noise (frames 1 and 3 decode, one loss reported); a compact DQPSK burst at a DBPSK
receiver; the margin test through AWGN (20 dB: margin yes; -4 dB: DBPSK decodes, margin no).
`ConnectionPolicy` 517/517 (a clean burst without margin resets the run). GUI gate A/B, every new
MC-DPSK feature off (`ULTRA_MCDPSK_RATE_ADAPT=0 ULTRA_MCDPSK_INFLIGHT_RTO=0
ULTRA_MCDPSK_COMPACT_FRAME=0`) vs all on, 1 KB, CFO 7.3 Hz:

| Cell (1 KB, one seed) | All off | All on |
|---|---|---|
| AWGN 0 dB, seed 42 | PASS 237 s, 40 bps (DBPSK, 0 retx) | PASS 131 s, 80 bps (DQPSK after one step up, 0 retx) |
| ITU Good 0 dB, seed 43 | PASS 490 s, 20 bps (18 timeouts) | PASS 231 s, 40 bps (6 timeouts; 2 steps up, 2 down; 3 frames lost) |
| AWGN -6 dB, seed 42 | FAIL at 600 s (22 timeouts) | PASS 451 s, 20 bps (21 timeouts; no step up, 12 bursts without margin) |
| ITU Good -3 dB, seed 42 | FAIL at 600 s (24 timeouts) | PASS 387 s, 20 bps (13 timeouts; 2 up, 2 down; 7 bursts without margin) |

With the rate change and in-flight timeouts but v2 frames (the combined A/B promised in the
`ULTRA_MCDPSK_RATE_ADAPT` entry below, same seeds) AWGN -6 and Good -3 still failed at 600 s; the
compact frames and the margin test pass them. OFDM is untouched: AWGN 20 dB, 4 KB,
all on: PASS 1230 bps at QPSK R1/2, as before. No `ultra_gui` crash in the 18 processes.

---

## 2026-11-11 — FIX(rx): MC-DPSK waveform swap freed under the chirp search (BUG-MCDPSK-CONFIG-SWAP-SIGSEGV)

**What was broken.** Two `ultra_gui` crashes on the GUI gate (08:49 and 10:57), both SIGSEGV in
`ChirpSync::detectChirpTemplateFFT` <- `MCDPSKWaveform::detectSync` <- `StreamingDecoder::searchForSync`
on the decode thread. `StreamingDecoder::setMCDPSKConfig` (and `setMCDPSKCarriers`) replaced
`waveform_` at once from the caller's thread, holding only the ring-buffer mutex, while the decode
thread runs the chirp search on the waveform outside that mutex: the old waveform (and its
`ChirpSync`) was freed under it. The race was old (the call came only at connect); the MC-DPSK
constellation change made it frequent (every sender-side change re-profiles the modem through
`notifyDataModeChanged` -> `setMCDPSKProfile`).

**Fix.** Same pattern as the 2026-05-28 `setDataMode` crash fix (§14.36): both setters store a
pending config, and `applyPendingMCDPSKConfig` rebuilds the waveform at the top of
`processBuffer`, on the decode thread, before the deferred data mode is applied.

**Tests.** ctest 116/116 (with the compact-frame change, next entry up). No crash report since the
fix: the 18 `ultra_gui` processes of that entry's A/B, whose sessions change constellation
mid-session, all exited cleanly.

---

## 2026-11-11 — FEAT(mcdpsk): the constellation changes during a session (ULTRA_MCDPSK_RATE_ADAPT)

**What was missing.** An MC-DPSK session kept its connect-time constellation for good. A wrong pick
never recovered (ITU Good -3 dB: DQPSK picked, 27 retransmissions, FAIL), and a link that could
carry DQPSK stayed at DBPSK: 40 bps from +3 down to -3 dB AWGN (1 KB, GUI gate).

**What changed.**
- Receiver (`connection_policy::McDpskRateController`): DOWN on any loss above DBPSK; UP by probing
  after a clean run as long as a failed probe costs (`mcDpskFirstProbeAfterCleanBursts`: the DQPSK
  window burst plus its timeout over one clean DBPSK cycle = 2 bursts at the production 3-codeword
  geometry), the run doubling (up to 8x) after each failed probe and resetting when a probe holds. Losses come from the decoder as they happen
  (`setMcDpskFrameLostCallback`: a continuation frame that is due but does not decode, a frame whose
  header decodes and the rest does not, a first frame that fails at every constellation while its
  data section reads above the burst's noise); a clean burst is a synchronous end-of-turn ACK with no
  hole. Evidence only moves the command when it is AT the commanded rung: the receiver decodes
  seconds behind the air and the sender queues bursts back to back, so a burst at another rung
  usually predates the command (the first version treated it as a failed probe and failed Good 0 dB).
- The command rides the tone ACK's 5-bit rung word, read per waveform (0 none, 1 DBPSK, 2 DQPSK).
- Sender: obeys between bursts, constellation only (`applyMcDpskTxModulation`: code rate,
  codewords per frame and ARQ geometry are shared by both rungs, so frames already cut resend as
  they are); ignores commands from ACKs older than the last applied one; drops one rung by itself
  before an ARQ tick that resends on timeout (`maybeFallBackMcDpskRungOnTimeout`, using the new
  `SelectiveRepeatARQ::timeoutRetransmitDue`).
- Receiver decoder: a connected burst's first frame whose first codeword fails at the configured
  constellation is re-demodulated at the other one before the false-lock and PING verdicts
  (`retryMcDpskFirstFrameConstellation`); the first-frame look-ahead covers one DBPSK codeword
  (`MCDPSKWaveform::getMinSamplesForFrame`); `MCDPSKWaveform::configure` keeps the frame's noise
  reference so the re-demodulation measures the same physical SNR.
- Binding: each delivered MC-DPSK frame's constellation reaches the Connection before `onRxData`.
- BUG-MCDPSK-RTO-FULL-WINDOW (`ULTRA_MCDPSK_INFLIGHT_RTO`, default ON): the MC-DPSK timeout is a
  table over the frames outstanding (`computeMCDPSKAckTimeoutMs` at n = 1..window, entry [window] =
  the old scalar), and a RESEND is armed from that table too (`retransmitFrame` used the full scalar,
  the same flaw that kept `ULTRA_INFLIGHT_RTO` from fixing the OFDM tail). The ARQ uses a table
  whenever one is supplied; wideband OFDM still supplies one only under `ULTRA_INFLIGHT_RTO=1`. A
  one-frame DBPSK resend now waits 22.0 s, not 43.6 s.
- Docs: INV-MCDPSK-RATE-001, map rows (knob + decoder retry), CLAUDE.md Mode 1.

**Tests.** ctest 115/115: `ConnectionPolicy` `test_mcdpsk_rate_controller` (codec, derived probe run,
neutral bursts at another rung, step-down, backoff cap) and `test_mcdpsk_inflight_timeout_table`;
`SelectiveRepeatARQ` `test_retransmit_timeout_follows_inflight_table` (a lone frame's resend waits
table[1]; a cleared table falls back to the scalar); `StreamingMCDPSK` DQPSK burst at a DBPSK receiver
and the reverse (all frames decode; fails with the retry removed), lost-frame report (a burst whose
tail is noise reports one loss at DBPSK). GUI gate A/B, same build, `ULTRA_MCDPSK_RATE_ADAPT=0` vs
default, interleaved, 1 KB, CFO 7.3 Hz:

| Case | Off | On (probe after 2, full-window timeout) |
|---|---|---|
| AWGN 0 dB s42 / s43 | 40 / 40 bps | 60 / 60 bps (DQPSK after 2 bursts, no retransmission) |
| AWGN +3 dB s42 | 40 bps | 60 bps |
| ITU Good 0 dB s42 | 558 s | 461 s |
| ITU Good 0 dB s43 | 532 s | FAIL at the 600 s limit (one failed probe cost ~70 s) |
| AWGN -6 dB s42 | FAIL at 600 s | FAIL at 600 s |
| AWGN 20 / Good 20 (OFDM, 4 KB) | 1230 / 1510 bps | 1230 / 1530 bps |

A failed probe got no ACK (nothing in the burst decoded), so the sender learned of it only from its
full-window timeout: the in-flight timeout above shortens that wait. A combined A/B (both features
off vs on) on the three weak cases follows in the next entry.

---

## 2026-11-11 — FIX(connect): the fading SNR boost needs a physical measurement (BUG-CONNECT-BOOST-NO-EVIDENCE)

**What was broken.** On ITU Good at -3 dB (GUI gate, 1 KB, seed 42, 7.3 Hz) the responder read
-3.9 dB data-aided and selected 7.1 dB, above the Good DQPSK floor (7.0): the session ran DQPSK
R1/4, which never decoded, and since MC-DPSK has no rate change after the pick, the transfer
failed after 27 retransmissions. The same sweep found the documented MC-DPSK floor stale: AWGN
+3/0/-3 dB pass with no retransmissions (40 bps), -6 dB passes (13 retransmissions, 20 bps),
-9 dB fails at the CONNECT frame (both chirps heard, both CONNECT codewords fail); Good 0 dB
passes (22 retransmissions, 20 bps).

**Root cause.** On fading channels `connectSelectionSnrDb` raises the reading toward a
dial-equivalent before comparing it with the dial-calibrated floors. The default affine map,
`clamp(19.55 - reading, +2, +11)`, was fitted on 48 connects all at 20 dB, so it adds +11 to every
reading below 8.55 dB. A cap, `min(sel, physical mean + 2)`, was meant to bound it, but every
physical-SNR producer records only frames whose signal power exceeds the noise (S > N), so on a
channel below 0 dB the ring is empty and the cap was skipped.

**Fix.** The data-aided reading is a lower bound on the channel SNR (measurement error only adds
to the EVM); the boost is a bet calibrated on strong links. `boundByPhysicalEvidenceDb` lets the
boost stand only with a physical measurement to cap it; without one, the selection is the reading,
or a bound derived from the reading itself (the Moderate saturation bound still applies). The two
GUI "~dial" readouts use the same rule (`evidenceBoundedDialEquivalentSnrDb`), so the meter shows
what the pick uses. No new constant: the 2 dB cap margin is now named `kPhysicalEntryCapMarginDb`.

**Also.** CLAUDE.md floors updated (MC-DPSK AWGN -6 dB, was 5 dB). Map rows corrected: the affine
basis is ON by default (map said OFF), the flat basis is 5.0 dB (map said 2.0).
BUG-CONNECT-PICK-LOW-SNR-FADING notes the case this does not cover (a physical mean exists and the
+2 margin lets OFDM in at Good 4-6 dB).

**Tests.** `ConnectionPolicy` 482/482: new `test_connect_selection_needs_physical_evidence` (the
-3.9 dB Good case picks DBPSK; a binding cap and a non-binding cap behave as before; the Moderate
saturation bound needs no physical measurement; AWGN unchanged); the boost-math checks now pass a
non-binding physical measurement. GUI gate, seed 42, CFO 7.3 Hz:

| Run | Before | After |
|---|---|---|
| Good 20 dB, 4 KB | sel 17.3, OFDM, 1510 bps | sel 17.3, OFDM, 1510 bps |
| Moderate 20 dB, 4 KB | sel 19.5, OFDM, 1510 bps | sel 19.5, OFDM, 1510 bps |
| Good -3 dB, 1 KB | sel 7.1, DQPSK, FAIL (27 retx) | sel -3.8, DBPSK, frames decode; file not done in 600 s (43.6 s retransmission waits) |

---

## 2026-11-11 — REMOVE(dsp): the unused `AGC` class

**What it was.** `ultra::AGC` (`include/ultra/dsp.hpp`, `src/dsp/filters.cpp`): a per-sample
attack/decay gain control (target 0.5, gain clamped to 0.001-1000). Nothing called it; its only
user was its own unit test (`DSPPrimitives` `test_agc`).

**Why it goes.** Dead code, and a level normalizer has no job on a receive path that reads no
absolute level (INV-RX-LEVEL-001).

**What changed.** The class, its definition and `test_agc` are deleted; `COVERAGE_MAP.md` and
`QUALITY_AUDIT.md` no longer list AGC among the DSP primitives.

**Tests.** Build clean (no new warnings); ctest 115/115 (TNCSession disabled as before), including
`DSPPrimitives`.

---

## 2026-11-11 — REMOVE(rx): the receive level normalizer (`ULTRA_RX_AGC`) and the fixed erasure-gate A/B arm (`ULTRA_BURST_ERASURE_ABSOLUTE`) (REMOVAL_BACKLOG R21)

**What they were.** `ULTRA_RX_AGC` (default off, 2026-06-16): a slow, amplify-only gain in
`StreamingDecoder::feedAudio` that lifted a quiet input toward 0.176 RMS, the level the absolute
receive gates had been set at (engage below a third of that, update only above 0.030 RMS, at most
x6). Only a no-op control and an engagement control were ever run; its benefit never was.
`ULTRA_BURST_ERASURE_ABSOLUTE` (default off): forced the legacy fixed 0.015 RMS burst erasure gate,
kept as the OFF arm of a rig A/B of the relative gate.

**Why they go.** Since 2026-11-10 no receive gate reads the absolute level (INV-RX-LEVEL-001,
BUG-RX-ABSOLUTE-LEVEL), so there is nothing left for a normalizer to make up for, and the AGC's own
constants were hand-set levels of exactly the kind that fix removed. The erasure A/B arm was kept
for a rig measurement whose level half the simulator now answers: `--rx-gain-db` lowers the receive
level without lowering SNR, and at -40 dB every frame the relative gate keeps decodes. The fixed
0.015 floor is wrong by construction (it erases every frame of a station 30 dB quieter). The backlog
entry asked for a rig session first; the user waived it ("we can remove the old agc").

**What changed.**
- `streaming_decoder.cpp` `feedAudio`: the AGC block is gone; the ring gets the samples as the sound
  card delivered them. `reset()` no longer re-arms it. `streaming_decoder.hpp`: `agc_level_est_`,
  `agc_gain_`, `agc_log_counter_` removed.
- `streaming_burst_interleave.cpp`: one erasure threshold, 0.055 x this group's anchor RMS with the
  digital-silence backstop, nothing erased without a captured anchor.
- Both knobs were off by default, so default behavior is unchanged.
- Docs: MODEM_INFRASTRUCTURE_MAP rows marked REMOVED; ENV_KNOBS_DEFAULT_OFF inventory rows, latching
  note and stale-row entry resolved, shortlist #7 is `ULTRA_BURST_RMS_DIAG` alone with the simulator
  result; REMOVAL_BACKLOG R21 DONE (queued as R20, which collided with the `huntForCodeword` entry).

**Tests.** ctest 115/115 (TNCSession disabled as before). GUI gate (`gui_qso_scenario.sh`, seed 42,
CFO 7.3 Hz, 4 KB, `--rx-gain-db G`), same numbers as on 2026-11-10:

| Channel | Receive level | Result | Rung | Goodput | 2026-11-10 |
|---|---|---|---|---|---|
| AWGN 20 dB | -40 dB | PASS, 0 retx, 0 erasures | QPSK R1/2 | 1230 bps | 1230 |
| AWGN 20 dB | 0 dB | PASS, 0 retx | QPSK R1/2 | 1230 bps | 1230 |
| AWGN 20 dB | +10 dB (clips) | PASS, 0 retx | 16QAM R2/3 | 1810 bps | 1820 |
| ITU Good 20 dB | -30 dB | PASS, 1 retx | 8PSK R2/3 | 1510 bps | 1510 |
| Narrowband, AWGN 20 dB | -30 dB | PASS, 0 retx | 8PSK R2/3 | 430 bps | 430 |

The +10 dB row ran the same rung with no retransmissions. The deleted code never ran by default, so
the 10 bps is the timing variation between two real-time runs.

---

## 2026-11-10 — FIX(rx): the receiver reads no absolute level; simulator receive-level control (BUG-RX-ABSOLUTE-LEVEL)

**What was broken.** A station hears its peer at whatever level its operator set (AF gain, USB
audio level, sound-card gain), tens of dB apart between setups. The simulator delivered every
station's audio at exactly its peer's transmit level, so receive gates written against that level
never failed a test. A new receive-level control (`gui_qso_scenario.sh --rx-gain-db G`, AWGN 20 dB,
4 KB) measured them: **-40 dB never connected** (the PING was skipped as silence), **-30 dB connected
and moved zero data frames** (every data frame after the burst header skipped; every tone ACK under
its floor, so the sender retransmitted on timeout), -20 dB passed. Narrowband failed the same way.

**What changed (every receive decision a ratio or relative to measured noise, INV-RX-LEVEL-001).**
- Sync search (`sync_controller.cpp::acquireSearchWindow`): the level clamps (0.015-0.040 RMS
  connected, 0.006-0.025 idle, 0.025 otherwise) are gone; only digital silence is skipped
  (`signal_policy::kDigitalSilenceRms` = 1e-7, under a 24-bit converter step). A noise-relative
  gate would have skipped low-SNR signals instead (the RMS rises only by sqrt(1 + SNR)); the
  correlators are the detectors. The dead `audio_active` parameter is removed.
- Tone-ACK detector: the candidate and accept floor was 5 % of the ideal Costas peak at the
  TRANSMIT amplitude; it is now `kCostasNoiseRatioFloor` = 2.2 x the noise-only expectation of the
  Costas statistic, measured at the tones of each frequency hypothesis in the window (four tones
  pooled, censored quartile). Measured on 1260 noise-only windows: the strongest candidate of a
  pass reaches p99.9 1.97, max 2.03. The old floor also sat at the noise mean at low SNR (handing
  noise to a 12-bit CRC); the new one never does. Monitor logs carry the ratio.
- MC-DPSK burst tail: was 0.012 RMS; now the next frame's in-band power against this burst's
  inter-chirp gap noise, within 3 combined chi-square spreads (`inBandPowerReadsAsNoise`).
- PING classifier: the 0.16 RMS "payload absent" arm (OR'd in always, contrary to its comment) is
  removed; the gap's noise reference is the larger of the inter-chirp gap and the idle floor (the
  F231 bench's noise breathes, as the physical-SNR code already handles); the unwritten-memory and
  noise-validity floors (0.001 and 1e-4 RMS) are digital silence.
- Idle in-band SNR: referenced to the peer's measured chirp power (chirp minus gap noise, same
  50-2950 Hz filter) instead of the simulator's 0.3048, and invalid until a peer is measured; a
  -30 dB input used to read +30 dB (it feeds the tone-ACK symbol choice and the operator meter).
- Carrier sense: the 0.005 RMS quiet floor is gone from the production config (below -52 dBFS of
  noise it made a peer under 0.005 read as idle).
- Burst erasure gate (`streaming_burst_interleave.cpp`): its relative rule (0.055 x this group's
  anchor RMS) kept a 0.005 RMS "essentially-silence" backstop, found by the sweep AFTER the first
  fixes: at -40 dB every member after the anchor (0.003 RMS) was erased and retransmitted (40
  erasures, 360 bps instead of 1230), and at -30 dB on ITU Good two faded frames were (1310 bps
  instead of 1510). The backstop is digital silence; without a captured anchor nothing is erased
  (was a fixed 0.015).
- Light-LTS data sync (`OFDMChirpWaveform::detectDataSync`): its leading-quiet pre-gate (first
  100 ms under 0.05 RMS, start above 3x that + 0.01) made every buffer below ~-13 dB "quiet-led"
  with no start ever found, so it searched only the buffer's first 4 symbols; now the leading
  100 ms is quiet when > 3x (RMS) under the buffer's loudest 100 ms, start above 3x that floor.
- Legacy fixed-offset burst continuation (only with burst interleaving on): "burst over" under a
  fixed 0.04 RMS -> under 0.15 x this frame's RMS (the old value at the simulator's frame level).
- Simulator: `RxGainChannelModel` / `ota_simulator --lobby-rx-gain-db` / `gui_qso_scenario.sh
  --rx-gain-db` (scale after the IF filter, full-scale clip; 0 = byte-identical).
- `ULTRA_RX_AGC` is superseded (REMOVAL_BACKLOG R21; deleted 2026-11-11).

**Tests.** `ToneBurstAckRoundTrip` (noise never reaches the floor; the same ACK at 0, -40, +20 dB
decodes with the identical ratio 7.957), `ChannelIdleNoiseSNRCalibration` (level invariance),
`ChannelBusyDetector` (-70 .. -10 dBFS), `StreamingFramePolicy` (a PING 60 dB quieter),
`ChannelCoreModels` (`checkRxGain`), `PingDetector` (all four recordings), `ToneBurstAckWatterson`
(passes; at 0 / -5 dB fading with 100-200 ms symbols 73/80 ACKs vs 79/80 with no floor at all: a
preamble faded deep can score under any noise-safe floor). Full ctest 115/115.

**GUI gate** (4 KB, seed 42, 7.3 Hz, AWGN 20 dB unless noted; the receive level is
`--rx-gain-db`, signal and noise scaled together):

| Receive level | before | after |
|---|---|---|
| -50 dB | — | PASS, 1230 bps |
| -40 dB | never connected | PASS, 1230 bps, 0 retransmissions |
| -30 dB | connected, 0 data frames | PASS, 1230 bps |
| -20 dB / 0 dB | PASS, 1230 bps | PASS, 1230 bps |
| +10 dB (clips at full scale) | PASS, 1820 bps | PASS, 1820 bps |
| narrowband, -30 dB | connected, 0 data frames | PASS, 430 bps (as at 0 dB) |
| ITU Good 20, -30 dB | — | PASS, 1510 bps (as at 0 dB) |
| MC-DPSK (AWGN 4, 1 KB), 0 / -30 dB | — | PASS, 40 / 40 bps |

No regression at the normal level, pre-change build (39783cd) vs this change, interleaved: AWGN /
Good / Moderate 20 dB x 3 seeds identical (1230/1230 bps; 1510-1520 both arms), and on the final
code AWGN 12 / Good 15 / Moderate 15 x 2 seeds identical within 10 bps (1820/1810, 770/770,
1510/1510, 1080/1080) with the same retransmissions. (AWGN 20 at 1230 bps vs AWGN 12 at 1820 is
the sender's tail hold on a 4 KB file, identical in both arms: the receiver commands 32QAM R2/3
and the switch would not fill a group before the file ends.)

## 2026-11-10 — FIX(narrow): the low-SNR PING path accepts narrowband chirps (BUG-NARROW-PING-GAP)

**What was broken.** Forced narrowband at AWGN 5 dB needed 4 PINGs and 91 s to connect. Below ~5 dB a
bare PING's silent gap fills with noise and only the noise-relative chirp-lock path recognizes it;
that path bounded the dual chirp's gap error at 1000 samples, which is +/-50 Hz on the wideband chirp
(10 samples/Hz) and +/-5.2 Hz on the narrowband handshake chirp (96 samples/Hz). A 7.3 Hz offset gave
1402 samples and every PING was refused.

**What changed.** `streaming_frame_policy.hpp`: `kPingMaxGapError` (samples) -> `kPingMaxChirpCfoHz` =
50 Hz; `evaluatePingFrame` takes the chirp's implied CFO in Hz. `StreamingDecoder` keeps the raw
dual-chirp CFO per sync (`sync_chirp_cfo_hz_`, before the tracker). Logs keep `gap_error=` and add
`chirp_cfo=`. Wideband behaviour is identical (gap / 20 <= 50 Hz is gap <= 1000).

**Verified.** GUI gate, forced narrowband, 2 KB, 7.3 Hz: AWGN 5 dB connects at 34.9 s (was 91 s) and
AWGN 3 dB at 38.3 s, both PASS (QPSK R1/4, 90 bps); wideband AWGN 5 dB unchanged (connects at 23.8 s,
PASS). `StreamingFramePolicy`, `PingDetector`, `CliLoopback` pass.

## 2026-11-10 — PERF(narrow): geometry-normalized TX level (~9 dB per rung), 500 ms anchor chirp, 4-frame bursts, re-measured ladder (BUG-NARROW-TX-LEVEL)

**What was broken.** Coherent narrowband worked but ran at 210-280 bps where a 500 Hz channel at
20 dB carries kilobits. Three losses multiplied: (1) the OFDM modulator used one output scale for
every geometry, so with the 1/N inverse FFT a narrowband symbol (2048 FFT, 21 carriers) left it 10.5
dB below a wideband one, the transmission's 0.8 peak normalization let the constant-envelope chirp
set the peak, and narrowband data rode 6.7 dB under the transmitter's budget: its 7.5 dB per-carrier
advantage was spent at the TX and it needed the same in-band SNR as wideband per rung; (2) each
burst paid a 2.2 s chirp anchor, a 1.1 s descriptor and a turnaround for only 3 frames (31 % of the
cycle); (3) the ladder, fixed for the session, was measured on the weak TX level.

**What changed.**
- `src/ofdm/modulator.cpp`: the output scale grows as N / sqrt(Ncar) from the wideband geometry
  `output_scale` was set on (Parseval: the same power per OFDM symbol for every geometry); wideband
  frames are byte-identical (factor exactly 1). Narrowband data RMS 0.101 -> 0.194.
- `presets::narrowbandOFDM()`: 500 ms anchor sweeps (was 1000; time-bandwidth 250, ~24 dB of
  processing gain; the narrowband MC-DPSK handshake chirp keeps 1000 ms); `kNarrowOFDMChirpDurationMs`
  follows it (test-pinned). Narrowband window 3 -> 4 frames per burst.
- `kNarrowCoherentLadder` re-measured on the new TX level: QPSK R1/2 8, R2/3 12, R3/4 15, 8PSK R2/3
  17 dB (was 10 / 15 / 18 / 22), still one column capped at 8PSK R2/3 for Moderate.
  Data: `docs/data/narrowband_rung_fer_txlevel_2026_11_10.csv`.

**Measured.** `measure_ack_fer --waveform narrow` AWGN 10 % FER points fell ~9 dB on every rung:
QPSK R1/4 5.7 -> -1.2, R1/2 8.0 -> -0.3, R3/4 9.0 -> 1.8, 8PSK R2/3 14.8 -> 5.8, 16QAM R3/4 17.9 ->
8.9, 32QAM R2/3 20.8 -> 11.8 dB (the harness normalizes whole bursts, chirp included, so it credits
~2 dB more than a peak-limited radio's +6.7 dB). Narrowband now needs 6-9 dB less in-band SNR than
wideband, as the per-carrier physics says. Moderate still holds 16QAM at >= 30 % FER and 32QAM at >=
60 % (0.5 Hz Doppler against 46.7 ms symbols).

**GUI gate (forced OFDM_NARROW, 4 KB, seed 42, 7.3 Hz, every file byte-exact).**

| Narrowband session | earlier today (2 KB) | now |
|---|---|---|
| AWGN 20 dB | QPSK R3/4, 280 bps | 8PSK R2/3, 430 bps, 0 retransmissions |
| AWGN 20 dB, 500 Hz IF filter | QPSK R2/3, 270 bps | QPSK R3/4, 340 bps, 0 retransmissions |
| ITU Good 20 dB | QPSK R3/4, 210 bps | 8PSK R2/3, 430 bps, 0 retransmissions |
| ITU Moderate 20 dB | — | 8PSK R2/3, 390 bps, 2 retransmissions |
| AWGN 10 dB | — | QPSK R1/2, 230 bps, 0 retransmissions |
| AWGN 5 dB | — | connected only at 91 s, then QPSK R1/4 ran out of the scenario budget |

At 5 dB the narrowband PING/PONG is marginal: the responder classifies a bare chirp by the gap RMS
against the training RMS (threshold 0.5), measured over the 3 kHz band while the signal occupies 500
Hz; two of four PINGs read 0.50-0.56 and were taken for frames (BUG-NARROW-PING-GAP, open). Full
ctest 115/115.
Single seed each; the file size doubled (less setup weight), so read the gains as indicative.

## 2026-11-10 — FEAT(narrow): coherent OFDM_NARROW returns and works end to end; narrowband handshake, anchoring, ACK band, timing and rate fixed (BUG-NARROW-MCDPSK-CONNECT, BUG-NARROW-NO-ANCHOR, BUG-NARROW-ACK-OUT-OF-BAND, BUG-NARROW-TIMING)

**What was broken.** Narrowband (500 Hz) sessions did not work at any level. OFDM_NARROW had been
dropped from the capability set on 2026-05-31 with the differential OFDM demod and never returned, so
a forced narrowband session negotiated wideband data. Underneath that: (1) the narrowband handshake
never connected (also on v0.6.2): the narrowband MC-DPSK preset's carriers were not orthogonal (133 Hz
apart at 93.75 baud, -10 dB leakage: a noiseless frame read ~8 dB) and the receiver demodulated the
DBPSK handshake with the preset's DQPSK; (2) a coherent narrowband receiver never anchored a burst:
the chirp-anchor machinery was gated on OFDM_CHIRP and `detectDataSync` rejected every narrowband warm
window (6656 < 3 x 2240 samples); (3) tone ACKs used the wideband plan (2400-2625 + 1075-1300 Hz),
outside a 500 Hz channel; (4) the narrowband ACK timeout timed every rung with one fixed pilot
spacing and did not budget the burst's chirp anchor and descriptor, so a QPSK R1/4 ACK arrived after
the monitor window; (5) the rate rule ("QPSK R1/2 from 18 dB AWGN / 20 dB Good, else R1/4", from
the retired cli_simulator's DQPSK sweeps) held a 20 dB link at R1/2 and a 15 dB one at R1/4.

**What changed.**
- `frame_v2.hpp`: OFDM_NARROW back in `ModeCapabilities::ALL`; only requested sessions reach it
  (automatic negotiation never picks it; `ConnectionPolicy` asserts it over an SNR x fading grid).
- MC-DPSK narrowband preset: 4 orthogonal carriers (3 symbol rates apart, 1289-1711 Hz), 1024-sample
  symbols, 375 bps raw; `WaveformFactory::createNarrowbandMCDPSK(session)` gives every modem-side
  narrowband waveform the session's constellation (encoder x3, decoder narrowband switch).
- Acquisition: the full-anchor search, `expectFullOFDMAnchorOnce`, light-reject escalation, crater
  re-anchor, burst marker, arrival prediction, ACK-listen suppression and the connect-time full
  preamble/anchor expectation take any OFDM mode; structure acquisition stays wideband-only on both
  ends (the narrowband sender never drops the chirp); `detectDataSync` accepts the LTS pair + 1.
- Tone ACK band plan (`ToneAckBand`, from the negotiated waveform on both stations): narrowband tones
  1375-1600 Hz, no diversity subband, full amplitude; the detector reports the unshifted dial offset.
- `narrowOFDMFrameTiming(mod, rate, cw)` uses the rung's own pilot spacing (control frames at QPSK
  R1/4) and `computeNarrowOFDMAckTimeoutMs` budgets `kNarrowOFDMFullAnchorExtraMs` (2.2 s) and the
  descriptor (QPSK R1/2 window 3: 15.6 -> 19.1 s; R1/4: 20.6 s).
- Rate: `kNarrowCoherentLadder` / `selectNarrowCoherentOFDM`, one fading-safe column for every
  channel class (a flat fade looks like AWGN to the narrowband fading index, and the rate is fixed
  for the session): QPSK R1/2 from 10 dB, R2/3 15, R3/4 18, 8PSK R2/3 22 (turbo), else R1/4. Data:
  `docs/data/narrowband_rung_fer_2026_11_10.csv`. The wideband entry caps that start low for the
  rate controller to climb from (`capInitialOFDMRate`, the RX-authority first-group probe to QPSK
  R1/2) apply only when the session's rate adapts (`Connection::entryRateCapsApply`: wideband, or
  narrowband with `ULTRA_RATE_ADAPT=1`); they had pinned every narrowband session to QPSK R1/2.
- OTASim: the receivers' IF filter, `RxBandpassChannelModel` (`gui_qso_scenario.sh --rx-filter
  LOW-HIGH`); `measure_ack_fer --waveform narrow`; `ptx -w narrow` sends narrowband control frames.

**Measured (narrowband FER sweep, `measure_ack_fer --waveform narrow --geometry production`, turbo,
7.3 Hz, 2 seeds x 20 frames; FER 10 % points, the 5 % floor is the harness's first frame).** AWGN:
QPSK R1/4 5.7, R1/2 8.0, R2/3 8.8, R3/4 9.0, 8PSK R2/3 14.8, 16QAM R1/2 14.9, R2/3 17.8, R3/4 17.9,
32QAM R2/3 20.8 dB. ITU Good fades flat (500 Hz has no frequency diversity): FER falls slowly (QPSK
R1/4 25 % at 10 dB, 7 % at 18); goodput crossovers QPSK R1/2 7, R3/4 12, 8PSK R2/3 17, 16QAM R2/3
19, R3/4 21, 32QAM 25 dB. ITU Moderate is harder (QPSK R3/4 55 % at 15 dB, 8PSK R2/3 12 % at 24,
16QAM 55-72 % at 22-28 dB). At the same in-band SNR narrowband needs about what wideband needs (QPSK
R1/2 6 dB, R3/4 9 dB on both): the modulator keeps the per-carrier amplitude, so narrowband data
leaves the TX 4.8 dB below wideband and its 7.5 dB per-carrier advantage is spent there (open lever).

**GUI gate (forced OFDM_NARROW, 2 KB, 7.3 Hz).** AWGN 20 dB QPSK R1/2 (old rule): PASS, 190 bps, 0
retransmissions. Behind a 500 Hz IF filter (1250-1750 Hz): every frame and every narrowband ACK
decoded (normalized peak 0.95-0.97), 0 retransmissions; the old rule's R1/4 ran out of the 218 s
scenario at 75 %. With the measured ladder and no entry caps (seed 42, 2 KB, 7.3 Hz, every file
byte-exact):

| Narrowband session | before (R1/2 / R1/4 rule) | after |
|---|---|---|
| AWGN 20 dB | QPSK R1/2, 190 bps | QPSK R3/4, 280 bps, 0 retransmissions |
| AWGN 20 dB, 500 Hz IF filter | QPSK R1/4, did not finish in 218 s | QPSK R2/3, 270 bps, 0 retransmissions |
| ITU Good 20 dB | QPSK R1/2, 160 bps | QPSK R3/4, 210 bps, 3 retransmissions |

Single-seed checks with a 2 KB file, so connection setup and the first burst weigh heavily.
Wideband unchanged (seed 42, 21 KB, final build): AWGN 20 dB 4010 -> 4000 bps (32QAM R2/3), Good 20
dB 3210 -> 3210 bps. Full ctest 115/115 (TNCSession disabled as before).

## 2026-11-10 — FIX(cli): `ultra ptx`/`prx` run the GUI's modem path; OFDM_NARROW geometry in ModemEngine; chirp correlation over silence; WAV resampler (BUG-CLI-PTX-PRX-BROKEN, BUG-GUI-NARROW-WIDEBAND-GEOMETRY, BUG-CHIRP-NORM-SILENCE, BUG-RESAMPLER-RATIO)

**What was broken.** A user reported that `ultra ptx`/`prx` did not work. Loopback (`ptx` ->
`prx`) showed: `prx` decoded OFDM only by default (PING, CONNECT, DISCONNECT needed `-w dpsk`),
never decoded MC-DPSK data, hard-coded DQPSK (OFDM is coherent-only: `Unsupported modulation`),
had no 8PSK/16QAM/32QAM, ran `-w narrow` on the wideband geometry, and fed a threaded ModemEngine
faster than real time so its search load-shedding dropped audio; `info` was stale. `ptx` built
DATA frames with `DataFrame::makeData` (sized from the payload) while a session sends
`makeFixedDataFrame` at the negotiated codeword count, so its frames matched no connected
receiver. Three faults sat in shared code:
- **GUI OFDM_NARROW ran the wideband geometry.** Only `ultra_tnc` applied
  `presets::narrowbandOFDM()`; the GUI (and so `ptx -w narrow`) kept FFT 1024 / 59 carriers under
  the narrowband label, so a GUI and a TNC in a narrowband session could not decode each other.
  The GUI's `--monitor-ofdm` defaulted to DQPSK, forced 4-codeword frames and had no 16/32QAM.
- **Chirp correlation over near-silence.** `ChirpSync::detectChirpTemplateFFT` divided the FFT
  correlation, whose rounding noise scales with the whole buffer, by each window's own energy from
  a float running sum. Over the near-silent gaps of a resampled file the normalized correlation
  reached 3477 and false chirps hid real ones (a 44.1 kHz WAV lost one frame in eight). Live
  receive audio always carries noise far above that floor.
- **Resampler.** It designed its 64-tap anti-alias filter for max(in, out) but ran it at in x up
  (7 MHz for 44.1 -> 48 kHz): any WAV not at an integer ratio of 48 kHz decoded as garbage.

**What changed.**
- `ModemEngine::joinConnectedSession(mode, mod, rate)` (`modem_mode.cpp`): the calls a connection
  makes after CONNECT_ACK and MODE_CHANGE (data mode, waveform, connected, handshake confirmed,
  `recommendCWCount` codewords). Used by the GUI's `--monitor-ofdm`, `ptx` and `prx`.
- `ModemEngine::applyOfdmGeometryFor` (called by `setWaveformMode` and `setConfig`): OFDM_NARROW
  takes the narrowband preset with the current data mode; any other waveform restores the wideband
  config. Read-only `setDecodeObserver` / `setPingObserver` taps (SNR, CFO, EVM; delivery is
  unchanged) and `getFixedFrameCodewords()`.
- `src/main.cpp`: `ptx` transmits from the session state (`makeFixedDataFrame` at the session's
  codeword count for OFDM data); `-m qpsk|8psk|16qam|32qam`; `.wav` output. `prx` plays the whole
  recording into one ModemEngine per station state (idle MC-DPSK, connected MC-DPSK, connected OFDM
  at each of the 11 wideband rungs and narrowband QPSK R1/4 and R1/2; `-w/-m/-r` narrow the set),
  in synchronous mode with `feedAudio` + `processRxBuffer` every 20 ms (the GUI's synchronous
  loop), with no callsign so it hears every address (ModemEngine otherwise takes its log label as
  the callsign and drops other stations' frames). Duplicates are merged; a PING that opens a decoded
  OFDM frame is left out (BUG-IDLE-PING-FROM-OFDM-CHIRP). WAV input at any rate. An earlier version
  of this fix gave `prx` its own `StreamingDecoder` setup, header discovery and a chirp splitter;
  all of it is gone: with session-sized frames, continuous ModemEngine receivers decode every frame.
- `sync::preferChirpAcquisitionWithoutHandshake()` (`acquisition_mode.hpp`), called by `prx` and by
  the GUI's OFDM monitor modes: a receiver without a handshake has no session CFO, and structure
  acquisition then throws away the CFO it measures (BUG-STRUCTURE-ACQ-DROPS-CFO, open). Measured on a
  12 kHz WAV at 18 dB with a 7.3 Hz offset: 4/8 frames with structure acquisition, 8/8 with chirp.
- `chirp_sync.hpp`: window energies from a double running sum, floored at 1e-6 of the buffer's
  energy (the FFT rounding noise, ~u log2 N of the buffer, then stays under ~1e-3 of a normalized
  correlation; only windows 60 dB under the buffer are touched).
- `src/dsp/resampler.cpp`: windowed-sinc interpolation at the fractional input position of each
  output (Blackman, 16 zero crossings, cutoff 0.46 x min(1, out/in) of the input rate, tabulated at
  512 phases), `flush()` for the stream end; `wav_io` calls it. `cli_enums`: `16qam/32qam/64qam`.

**Verification.**
- New CTests: `CliLoopback` (11 cases: PING via WAV, CONNECT, DISCONNECT, MC-DPSK data, OFDM QPSK
  R1/2 with every receiver, 8PSK R2/3, 16QAM R3/4, 32QAM R2/3, narrowband QPSK R1/4 data, narrowband
  PING and DISCONNECT; 5 s; it fails on a wrong expectation) and
  `Resampler` (8/12/16/44.1 -> 48 kHz error below -60 dB, 96 -> 48 kHz rejection, streaming = one
  shot). Full ctest: 114/114 (TNCSession disabled as before), then `CliLoopback` + `Resampler`.
- A 34 s file of 8 frames with 1 s gaps (PING, CONNECT, OFDM QPSK R1/2, 8PSK R2/3, 16QAM R3/4,
  32QAM R2/3, MC-DPSK DATA, DISCONNECT): 8/8 from a clean 48 kHz WAV, from a 12 kHz WAV at 18 dB
  with +7.3 Hz (KiwiSDR-like), and from a 44.1 kHz WAV (7/8 before the chirp fix). `prx` takes
  27-31 s for it with all 14 receivers.
- `ptx -w narrow`: 99 % of the post-chirp power in 1247-1755 Hz (was 129-2937 Hz).
- GUI gate (one seed each, 21 KB, 7.3 Hz): AWGN 20 dB PASS 4010 bps, Good 20 dB PASS 3210 bps, both
  files byte-exact (single-seed smoke runs, not an A/B; the wideband session path is unchanged
  except the chirp normalization over near-silence). A forced OFDM_NARROW session failed at
  CONNECT before any OFDM_NARROW frame was sent; released v0.6.2 fails it identically
  (BUG-NARROW-MCDPSK-CONNECT, open), so the narrowband geometry is verified offline only
  (`CliLoopback` `ofdm_narrow`, spectrum above).
- `ptx -w narrow` with `ping`/`connect`/`disconnect` now sends the narrowband control waveform
  (`setNarrowbandControl`, as the GUI does with OFDM_NARROW forced).

## 2026-11-10 — RELEASE: v0.6.2-pre-alpha

Version 0.6.1 -> 0.6.2 in `CMakeLists.txt` (the binaries, the TNC `VERSION` reply and OTASim
report it). **Not compatible over the air with 0.6.1:** the CONNECT frame is now 35 bytes in 2
codewords (INV-HANDSHAKE-001), so both stations must upgrade. Contents since v0.6.1 (4 commits):
connection setup 24.0 -> 13.7 s (0c0c920); a burst that proves nothing restores the handshake CFO
instead of 0 Hz (df9763e); LTS locks at the top of the peak, fading +10..+13 % (0e4c1ac); 16QAM
R3/4 and 32QAM R2/3 rungs with constellation-aware EVM thresholds, AWGN +8..+19 % (9c54784).
README: latest release, v0.6.2 results, rung table. Not yet measured on hardware.

## 2026-11-10 — FEAT(rate): 16QAM R3/4 and 32QAM R2/3 rungs, EVM thresholds carried between constellations (INV-RATE-EVM-003, INV-RATE-RUNG-001)

**What was missing.** The top auto rung was 16QAM R2/3 (2.67 bits per carrier). 16QAM R3/4 was a
ladder hole (20 % error floor on Good with LDPC data frames) and 32QAM had no rung. Re-measured on
the turbo PHY (`measure_ack_fer`, production geometry, `--cfo-hz 0`, 3 seeds x 40 frames; FER %):

| Rung | AWGN 50 % point | Good 20 / 22 / 24 / 26 / 28 dB | Moderate 24 / 28 / 32 dB |
|---|---:|---|---|
| 16QAM R2/3 | 11.7 dB | 8 / 2 / 0 / 0 / 0 | 14 / 6 / 2 |
| 16QAM R3/4 | 13.0 dB | 22 / 12 / 5 / 2 / 1 | 27 / 15 / 6 |
| 32QAM R2/3 (cw16) | 15.6 dB | 36 / 20 / 12 / 2 / 0 | 38 / 22 / 15 |

8PSK R3/4 now decodes on fading but 16QAM R2/3 delivers more at every SNR (stays disabled);
32QAM R1/2 is dominated by 16QAM R2/3; 32QAM R3/4 (denser pilots, a grid change) is within 4 %
of 32QAM R2/3 and was left out.

A second problem blocked 32QAM: the selector judges every rung from the EVM of frames sent on the
current rung, and the decision-directed EVM reads high by a constellation-dependent amount near
each constellation's operating point (true 12 dB: QPSK 12.3, 16QAM 13.0, 32QAM 15.2 dB). 16QAM
frames on a channel where 32QAM R2/3 loses no frame (AWGN 18 dB) read 15.2 dB, under 32QAM's own
threshold.

**What changed.**
- `src/ofdm/dd_evm_model.hpp` (new): the receiver estimator's expected reading at a true SNR, in
  closed form per constellation (PAM per axis for QPSK/16QAM/32QAM/64QAM/BPSK, a 1-D integral for
  8PSK), with its inverse. `evmThresholdOnFramesDb` carries a rung's threshold to the frames'
  constellation; the selector stores each frame's modulation. Identity on a rung's own frames.
- `waveform_selection.hpp`: rung index 10 = 32QAM R2/3 (fits the 4-bit authority field);
  `CoherentRung::turbo_only`, checked by every ladder consumer (`coherentRungUsableWithDataFec`);
  16QAM R3/4 and 32QAM R2/3 rows in the default ladder (connect-time Good anchors 27 / 28 dB, above
  16QAM R2/3's 26, so the connect pick below 27 dB is unchanged); 32QAM EVM demote floor 20.5.
- `connection_policy.hpp`: 32QAM frames carry 16 codewords (the 4 x bits-per-symbol rule, capped).
- `evm_rate_selector.hpp`: turbo thresholds 16QAM R3/4 13.4 -> 12.3 (measured), 32QAM R2/3 15.5.
- `latent_rate_controller.hpp`: measured thetas 16QAM R3/4 22.0 -> 19.5, 32QAM R2/3 22.3 (16QAM
  R2/3 plus the measured turbo spacing on Good, +1.7 / +4.5 dB); July set 22.0 / 24.8 (derived).
- Tools: `measure_ack_fer --mod qam32`; `gui_qso_scenario.sh --expect-mod 32QAM`.

**Verification.** New CTests `DdEvmModel` (closed forms vs a brute-force run of the receiver's
estimator, 6 constellations x 7 SNRs within 0.06 dB) and `WaveformPolicyLdpc` (the new rungs vanish
with LDPC data frames); `EvmRateSelector`, `WaveformPolicy`, `RxAuthority` updated (tests that
compared raw EVMs across constellations, and one that assumed 16QAM R2/3 was the ladder top). Full
`ctest` 113/113. Model check against measured frames: on AWGN the true SNR inferred from 16QAM
frames predicts 8PSK and 32QAM frames' EVM within 0.3 dB up to 16 dB EVM. GUI gate, forced rung,
AWGN 25 dB, 21 KB: 16QAM R2/3 3600, 16QAM R3/4 4270, 32QAM R2/3 4390 bps (cw8). Adaptive A/B on
top of the LTS timing fix, interleaved, 5 seeds, 7.3 Hz offset, bps:

| Scenario | Timing fix only | + new rungs | Change | Paired t p | Sign |
|---|---:|---:|---:|---:|---|
| AWGN 15 dB (21 KB) | 3606 | 3900 | +8 % | <0.001 | 5-0 |
| AWGN 20 dB (50 KB) | 4258 | 5060 | +19 % | <0.001 | 4-0 |
| AWGN 25 dB (50 KB) | 4262 | 5060 | +19 % | <0.001 | 5-0 |
| ITU Good 20 dB (21 KB) | 3012 | 3200 | +6 % | 0.19 | 4-0 |
| ITU Good 25 dB (50 KB) | 4030 | 4318 | +7 % | 0.14 | 3-2 |
| ITU Good 30 dB (50 KB) | 4162 | 4115 | -1 % | 0.61 | 2-2 |
| ITU Moderate 20 dB (21 KB) | 2472 | 2398 | -3 % | 0.56 | 2-3 |

Both changes against v0.6.1-era `main` (df9763e): AWGN 15/20/25 +8 / +19 / +19 %, Good 20/25/30
+20 / +18 / +13 % (p 0.02 / 0.01 / 0.06, 5-0 each), Moderate 20 +8 % (n.s.). On Moderate 20 the new
rungs were never used (the -3 % is run-to-run spread); on Good 30 32QAM loses 10-15 % of frames on
the GUI path and roughly ties 16QAM R3/4.

**Open.** 32QAM gets no decision-directed channel tracking (`use_coherent_dd` covers 8PSK and
16QAM through per-modulation gates; generalize them from the constellation geometry); a cross-shaped
32QAM would need ~1.1 dB less than the rectangular one; on the GUI gate frames read ~1.8 dB less
EVM than in `measure_ack_fer` at the same nominal SNR.

## 2026-11-10 — FIX(sync): an LTS lock is the top of the peak, not where it crosses 0.95 (INV-SYNC-LTS-001)

**What was broken.** BUG-LTS-EARLY-EXIT: on the GUI gate a third of high-SNR burst groups had every
data frame sliced ~33 samples early, and those frames read 6-8 dB less EVM (AWGN 20: 18.4 -> 12.5 dB).
`OFDMChirpWaveform::detectDataSync`, which places a group's first data member (the others follow at
stride, INV-SCO-001), stopped its coarse scan at the first offset above 0.95. Two identical LTS
symbols give a Schmidl-Cox peak about one symbol wide with a flat top, so at high SNR it clears
0.95 tens of samples before the start (`sc=0.95 mf=0.07` on a bad lock, `sc=0.93 mf=0.95` on a good
one). 16QAM R2/3 mostly survived the loss; a 16QAM R3/4 group did not (2/8), and the rate
controller then stayed low for the rest of the transfer.

**What changed.** The scan continues one symbol past the first high-confidence crossing; for any
detected peak, the matched filter against the known LTS places the lock: its maximum over the peak
region (one symbol either side of the crossing, or of the best detection when nothing crossed),
refined in 1-sample steps, when it clearly sees the LTS (>= 0.5; payload projects at ~0.05). The
reported correlation stays the detection's own, so every acceptance decision is unchanged. Two
intermediate versions were measured and rejected: the plain maximum of the flat top (a noise draw:
51 samples off at 12 dB) and a matched-filter search after the crossing only, which locked the
filter's side peak at the second LTS symbol, one symbol late, and lost whole groups (AWGN 20 dB
4250 -> 2940 bps).

**Verification.** `WaveformLoopback` `test_ofdm_chirp_data_preamble_timing_high_snr`: LTS after
data, 7.3 Hz, all eight coarse-grid phases at 12/15/20/25/30 dB, wideband within 2 samples and
narrowband (FFT 2048, 21 carriers) within 4 (old detector -37, the rejected version +1120). Full
`ctest`. GUI gate, interleaved builds, 5 seeds, 7.3 Hz offset (21 KB at AWGN 15, Good 20,
Moderate 20; 50 KB otherwise), goodput in bps:

| Scenario | Before | After | Change | Paired t p | Sign |
|---|---:|---:|---:|---:|---|
| AWGN 15 dB | 3598 | 3606 | 0 % | 0.10 | 3-0 |
| AWGN 20 dB | 4254 | 4258 | 0 % | 0.18 | 2-0 |
| AWGN 25 dB | 4262 | 4262 | 0 % | 1.00 | 1-1 |
| ITU Good 20 dB | 2658 | 3012 | +13 % | 0.14 | 3-1 |
| ITU Good 25 dB | 3650 | 4030 | +10 % | 0.02 | 5-0 |
| ITU Good 30 dB | 3770 | 4162 | +10 % | 0.04 | 4-0 |
| ITU Moderate 20 dB | 2230 | 2472 | +11 % | 0.30 | 4-1 |

All transfers CRC-clean; one Good 30 pair is missing (the gate script exited during connect,
BUG-GATE-SCRIPT-SILENT-EXIT).

Also filed while measuring (open): BUG-STRUCTURE-ACQ-DROPS-CFO — the structure-acquisition
detector measures a burst's residual CFO but hands the decoder the tracked value, so with an empty
or >5 Hz-wrong tracker every frame fails (`measure_ack_fer --cfo-hz` with the default stack).

## 2026-11-10 — FIX(cfo): a burst that proves nothing restores the handshake CFO, not 0 Hz (INV-CFO-006)

**What was broken.** BUG-CFO-REVOKE-TO-ZERO: when the first OFDM burst of a session could not be
proven (descriptor lost on a marginal link), `CFOTracker` revoked the tracked CFO to the 0 Hz
default because no delivered group had certified a value yet. The handshake had measured 7.4 Hz
on two LDPC-verified frames; the LTS saw the 7.29 Hz error but may correct an uncertified prior
only within the 5 Hz phantom bound, so every later frame decoded as noise and the link died
(Good@6 runs: 88 retransmissions, 0 bytes; the 2026-11-09 dial-15 stall has the same signature).

**What changed.** `CFOTracker::setSessionReference` (set with the handshake CFO by
`StreamingDecoder::setKnownCFO` at connect, cleared by `reset`); `reconcileUncertainBurstEnd` and
both no-certificate paths of `applyBurstDecodeOutcome` restore it (established, uncertified) and
report `RESTORED_SESSION_REFERENCE` ("restore-session-reference"); the 0 Hz default only when
there is no reference. Certificates still take precedence.

**Verification.** `StreamingSignalPolicy` (all three revoke paths, certificate precedence, reset,
non-finite reference); full `ctest`. GUI gate, Good@6 2 KB, seeds 42-49, interleaved builds:

| Seed | without | with |
|---|---|---|
| 43 (first descriptor lost) | FAIL, 0/14 frames, `revoke-no-certificate` | PASS 510 bps, 14/14, `restore-session-reference` |
| 44, 45 | PASS 270, 510 | PASS 270, 510 |
| 47, 48, 49 | PASS 450, 270, 420 | PASS 500, 260, 360 |
| 42, 46 | FAIL (MC-DPSK, time limit, 26 / 30 frames) | FAIL (same, 26 / 30 frames) |

AWGN@20 21 KB 3610, Good@20 21 KB 3210, Moderate@10 910: unchanged.

## 2026-11-10 — PERF(handshake): 2-codeword connect frames and an early PING verdict, 24.0 → 13.7 s (INV-HANDSHAKE-001/002)

**What was slow.** "Connecting" to "Connected" took 24.0 s on every GUI-gate run (89 runs,
23.9-24.1 s); the first data burst followed at 26.1 s. Two thirds of it was the two connect
frames: a 45-byte ConnectFrame padded to a fixed 4-codeword R1/4 frame on the robust 8-carrier
DBPSK profile, 8.3 s of airtime each (frame bytes 40-44 sat in CW2 and CW3 was pure padding).
10 of the 45 bytes were the destination callsign, which no receiver uses (address filtering is
`dst_hash`; the hash-addressed ACK variants already sent it empty).

**What changed.**
- `ConnectFrame`: the destination callsign is no longer on air (field and `getDstCallsign`
  removed): 17 + 16 + 2 = 35 bytes. Each station still sends its own callsign in its own frame
  (station identification).
- `v2::kConnectFrameCodewords` = 2, pinned by two static_asserts as the smallest R1/4 frame that
  holds a ConnectFrame. Used by every connect-specific site: the encoder's fixed CONNECT, the
  receiver's fixed-CONNECT wait (`pending_total_cw_`) and decode (`tryFixedConnectFrame`), the
  half-open CONNECT fallback span, `Connection::connectControlFrameAirtimeMs` (8504 → 5048 ms,
  so the CONNECT retry interval drops from 34.0 s to 20.2 s and the responder fail-safe with it).
- Displays: the GUI shows the local callsign as the destination (existing fallback); the CLI
  prints the destination hash.
- **Over the air:** not compatible with v0.6.1 (a 45-byte CONNECT is not understood).

**Verification.**
- `FrameV2` (35-byte roundtrip, `TOTAL_CW` = 2, hashes), full `ctest` 111/111; `StreamingMCDPSK`
  CONNECT loopback and half-open fallback, `UltraTncSimAudio` (two TNCs connect end to end).
- GUI gate, interleaved old/new builds, 11 scenarios (AWGN 20 and 3, Good 20 / 6 / 4, Moderate 10,
  hardware-TX dial 15): "Connected" at 24.0 → 17.0-17.1 s in every one, every connect on its
  first CONNECT in both arms, including AWGN@3 and Good@4. First data 26.0 → 19.1 s.
- Not a handshake effect but seen in the same batch: three low-SNR fading transfers failed on
  the new build. Two were BUG-CFO-REVOKE-TO-ZERO (the first burst lost its descriptor and the
  receiver's CFO was revoked to 0 Hz — the whole timeline is 7 s earlier, so a different burst
  met the fade); one connected into MC-DPSK and hit the 1 KB time limit. The connect picks of
  those pairs were identical OFDM picks at a "selection SNR" of 8-10 dB while the CONNECT itself
  measured 0-3.6 dB (pre-existing; see KNOWN_BUGS).
- Entry measurement: the data-aided connect SNR now averages a 3.5 s frame instead of 6.9 s, so
  the fading entry pick is noisier; the entry calibration was measured on 4-CW CONNECTs.

**Second part: the PING/PONG verdict.** A disconnected MC-DPSK receiver classified a bare chirp
only once a whole one-codeword control slot had arrived (92 160 samples, 1.92 s after the training
symbols), although PATH1's silence test reads only the training span plus a 5 000-sample window
(14 216 samples). Now `checkIfReadyToDecode` first releases such a frame at `pingWindowSamples()`
(the same span `decodeCurrentFrame` evaluates, asserted equal); a silent PING is emitted at once,
anything else is held (`ping_window_checked_sync_pos_`, sync_position_ untouched) for the full
requirement, where the CW0 / fixed-CONNECT decode and PATH2 run on the full slice exactly as
before. No wire change. GUI gate, interleaved builds (both with the 2-codeword frame):

| Scenario | PONG heard | Connected (before → after) |
|---|---|---|
| AWGN@20 | 6.7 → 3.5 s | 17.0 → 13.7 s |
| Good@20 | 6.8 → 3.5 s | 17.1 → 13.8 s |
| Moderate@10 | 6.8 → 3.5 s | 17.1 → 13.8 s |
| Good@6 | 6.8 → 5.1 s | 17.1 → 15.4 s (one of the two verdicts needed PATH2) |
| AWGN@3 | 6.7 → 6.7 s | 17.0 → 17.0 s (noise fills the window: PATH2, as before) |

All connects on the first CONNECT. Together: "Connecting" to "Connected" 24.0 → 13.7 s and the
first data burst 26.1 → 15.8 s on clean and Moderate channels.

## 2026-11-10 — RELEASE: v0.6.1-pre-alpha

Version 0.6.0 -> 0.6.1 in `CMakeLists.txt` (the binaries, the TNC `VERSION` reply and OTASim
report it). **Not compatible over the air with 0.6.0:** OFDM control frames are whitened
(INV-FRAME-WHITEN-001) and a 0.6.0 receiver cannot read them (a 0.6.1 receiver still reads
0.6.0's), so both stations must upgrade. Contents since v0.6.0 (3 commits): a real station's TX
levels and ALC/PA in OTASim and the PAPR-corrected connect pick (3eef623); the burst header no
longer sets OFDM's TX level, +2.0-2.9 dB on a peak-limited transmitter (d8c56c1); asynchronous
tone ACKs sent instead of always dropped, GUI and TNC (ed16731). README: latest release, the
real-station level result, roadmap. Not yet measured on hardware.

## 2026-11-10 — FIX: asynchronous ACKs are sent once the peer stops, not dropped (INV-TONE-ACK-005)

**What was broken.** An ACK without completed-turn provenance (descriptor lost, the turn's
marked last frame lost) was deferred by listen-before-ACK while the decoder had RX evidence
within 13 s (`kDescriptorLostReverseTxHoldMs`), and dropped at its 2.5 s deadline if the evidence
was still that recent. The evidence was the decode that produced the ACK, so every such ACK was
dropped; `ultra_tnc` dropped it on the spot. The sender then retried to its cap
(BUG-ASYNC-ACK-ALWAYS-DROPPED).

**What changed.**
- `connection_policy`: `decideDeferredToneAck` (3 quiet polls send; at the deadline, declared
  airtime or new decoder evidence drop, energy-only busy sends — F127/F129/F176 unchanged),
  `deferredToneAckSeesNewInbound` (decode-driven ACK: only a substantive stamp newer than the
  ACK's own decode; the backstop timer's re-confirm: the old age rule), `toneAckIsTimerReconfirm`,
  `ackCcaDeferMs` / `deferredToneAckBudgetMs` (shared), knob `ULTRA_ASYNC_ACK_NOVELTY` (default on;
  `0` = the old rule everywhere, TNC immediate drop).
- Decoder: `lastAnchoredBackstopMs` — stamped right before the anchored-burst backstop requests
  its re-confirm, so the frontend knows that ACK came from a timer.
- GUI `App::maybeFireDeferredAck` uses the shared policy; `ultra_tnc` defers an uncertain ACK and
  polls it from `tick()` with the same policy instead of dropping it.
- Why the backstop keeps the age rule: the first version sent it like any async ACK, and on
  Moderate@10 s43 it was keyed seven times onto the sender's RTO resends (the backstop fires
  about when that resend starts, before it has produced any evidence; CCA missed it on fading):
  112 retransmissions, FAIL. Filed as BUG-BACKSTOP-RACES-RTO.

**Verification.**
- CTest `ConnectionPolicy` 455/455 (new `test_deferred_tone_ack_policy`); full `ctest` 111/111.
- GUI gate, interleaved pairs in one build (`ULTRA_ASYNC_ACK_NOVELTY=0` vs default), MC-DPSK
  pinned (`ULTRA_FORCE_WAVEFORM=MC_DPSK`), Good@8, 2 KB, 7.3 Hz; frames delivered out of 42
  before the time limit (most runs on both arms hit it at 90 bps):

  | Seed | old rule | fix | deferred async ACKs |
  |---|---|---|---|
  | 42 | 16 | 21 | old: 2 dropped; fix: 3 sent |
  | 43 | 27 | 27 | none |
  | 44 | 35 | 30 | none |
  | 45 | 42 (PASS) | 42 (PASS) | none |
  | 46 | 18 | 33 | old: 1 dropped; fix: none |
  | 47 | 4 | 21 | old: 5 dropped; fix: 4 sent |
  | 48 | 36 | 36 | none |
  | 49 | 10 | 24 | old: 3 dropped; fix: 3 sent |

  Total 188 -> 234 (+24 %); paired t p ~= 0.10, sign test 4-1 (p = 0.38) — suggestive at n = 8,
  not significant. The mechanism is unambiguous: 11/11 deferred async ACKs dropped vs 0/10.
- Good@6 s42-47 (4 KB) and Moderate@10 s42-49 (2 KB, OFDM) ran with the first version, which
  differs from the final rule only on backstop re-confirms (present only in Moderate@10 s43):
  async ACKs were rare there and the other pairs equal within run-to-run spread. Moderate@10 s43
  rerun with the final rule: PASS 190 bps, its three backstop re-confirms dropped as before (old
  rule FAIL in that run; the trajectory is chaotic — in the earlier pair the old rule passed).
  No regression: AWGN@20 3610, Good@20 3190 / 3210 / 3180 (s42 twice, s43), hardware dial 16
  940 bps.

## 2026-11-10 — FIX: the burst header no longer sets OFDM's TX level (INV-FRAME-WHITEN-001)

**What was broken.** On a peak-limited transmitter every burst is scaled to its loudest sample,
and in every OFDM burst that sample was in the BURST_HEADER descriptor, not the data. A control
frame is one R1/4 LDPC codeword without interleaving, so its first symbols carry the 20 header
bytes as systematic bits; the fixed fields put one QPSK point on 34 of the 59 carriers, which add
in phase: 15.3 dB over the burst RMS, against 12.3-13.3 dB for the data that follows. That one
symbol held OFDM data 2.0-2.9 dB down, most of the 3.2 dB gap to the MC-DPSK CONNECT that made
the PAPR correction keep real stations on MC-DPSK up to dial 17. Found with a TX recording
(`gui_qso_scenario.sh --tx-model hardware --record`). Also: one fixed settling-fill symbol of
the chirp-less burst peaked at 13.1 dB. (BUG-BURST-OPENING-SETS-PEAK.)

**What changed.**
- `frame_v2.hpp/.cpp`: `kControlFrameWhitening` (20 SplitMix64 bytes; static checks that the
  whitened magic `38 50` reads as neither a raw header, a data codeword nor a PHY mask header),
  `whitenControlFrame`, `unwhitenControlCodeword` (restores a decoded codeword that starts with
  the whitened magic, leaves anything else alone), `controlFrameWhiteningEnabled`
  (`ULTRA_CONTROL_WHITEN`, default on, sender only); `decodeSingleCodeword` unwhitens.
- TX: `StreamingEncoder::encodeFrameBytes` whitens a 20-byte OFDM control frame before LDPC.
- RX: the decoder's LDPC codec is wrapped in `ControlUnwhiteningCodec` (`frame_decoder.hpp`;
  all nine `codec_->decode` sites), and `robustDecodeSingleCW` unwhitens: the LDPC decode does
  not depend on the whitening, so no decode site changes and no header peek sees a whitened frame.
  Raw frames (MC-DPSK control frames, `ULTRA_CONTROL_WHITEN=0` senders) still decode.
- `OFDMChirpWaveform::generateSettlingSymbols`: one symbol per draw, redrawn while its sample
  peak exceeds 10 dB over its RMS (the median single-symbol peak of random 59-carrier OFDM).
- `connection_policy::peakNormalizedOfdmBelowMcDpskPriorDb`: the PAPR correction's prior is 1.0 dB
  (measured: 0.79-1.23 dB on the 5-6 s entry bursts), 3.4 dB with `ULTRA_CONTROL_WHITEN=0`.
  `App::txPaprPriorDb` and `ultra_tnc` use it.
- **Over the air:** a receiver older than this cannot read whitened control frames. Upgrade both.

**Verification.**
- CTest `ControlFrameWhitening` (new): 23 control frames round-trip byte-exact whitened and
  legacy; raw headers and data codewords untouched; the codec wrapper; descriptor envelope peak
  13.1 -> 10.3 dB over its RMS; settling fill bounded at 10 dB and within 0.2 dB of the data level.
- TX recordings, AWGN@20, `--tx-model hardware`: OFDM burst levels -10.6 / -10.5 / -11.6 ->
  -8.2 / -8.3 / -8.6 dB vs the reference (CONNECT -7.7 unchanged); each burst's peak is now its
  own data's; CONNECT-vs-data body gap 3.2 / 3.2 / 2.7 -> 0.8 / 1.1 / 0.2 dB.
- GUI gate, same jobs on both builds (AWGN s42 7.3 Hz 2 KB `--tx-model hardware`, correction on;
  single runs):

  | Dial | before | after |
  |---|---|---|
  | 14 | MC-DPSK 90 bps | MC-DPSK 90 bps |
  | 15 | MC-DPSK 90 bps | OFDM QPSK R2/3 770 bps |
  | 16 | MC-DPSK 90 bps | OFDM QPSK R3/4 970 bps |
  | 17 | MC-DPSK 90 bps | OFDM QPSK R3/4 960 bps |
  | 18 | OFDM 810 bps | OFDM 950 bps |

  Default simulator unchanged: AWGN@20 21 KB 3590 -> 3600, Good@20 s42 3190 -> 3210, s43
  3180 -> 3180. Good@20 `--tx-model hardware --tx-pa drive_db=3`: 2090 -> 2220 (one fading run,
  not evidence).

## 2026-11-09 — FEAT(sim) + FIX: a real station's TX levels in OTASim; PAPR-corrected connect pick (INV-SNR-PAPR-001)

**What was missing / broken.**
- The default simulator scales every burst to the same AVERAGE level; a real station (and our
  hardware TX path, `normalizeTxBurstForHardware`) scales to the same PEAK. OFDM has the higher
  peak-to-average ratio, so on a real radio the OFDM data arrives weaker than the MC-DPSK CONNECT
  that the connect SNR is measured on. Measured on the production encoder at the hardware peak
  target, in-band level vs the simulator reference: PING -6.1 dB, CONNECT -7.7 dB, OFDM data
  -10.5 dB (chirp-anchored) / -11.6 dB (chirp-less). The receiver confirmed it: at the same dial
  the MC-DPSK CONNECT read 8.4 dB and the OFDM data `channel 5.1±0.7` dB, a 3.3 dB gap.
- The connect pick compared that MC-DPSK SNR against OFDM floors measured in OFDM's own SNR, so a
  real station entered OFDM about 3.4 dB below its floor. Shown on the gate: with the hardware TX
  model at dial 15 (CONNECT 7.4 dB, OFDM about 4 dB) the uncorrected link entered OFDM QPSK R1/4
  and never delivered a byte in 290 s (see BUG-ASYNC-ACK-ALWAYS-DROPPED for the stall).
- OTASim had no model of the sending radio's ALC or PA.

**What changed.**
- `ota_channel_core`: `TxPaAlcChannelModel` (the sender's ALC and PA, applied to its audio before
  fading and noise). ALC: envelope gain with attack/release (2 / 300 ms) holding drive x |a(t)|
  at the PEP; PA: Rapp AM/AM (p 2, saturation 3 dB above PEP). Both are real-valued gains on the
  analytic envelope, so the output is the input delayed 127 samples times one gain; the 255-tap
  Hilbert only estimates the envelope. `TxPaConfig`, `parseTxPaSpec`, `ChannelConfig::tx_pa`,
  `SessionConfig::tx_pa`; `ota_simulator serve --lobby-tx-pa SPEC`;
  `gui_qso_scenario.sh --tx-pa SPEC` and `--tx-model sim|hardware` (hardware sets
  `ULTRA_SIM_PAPR_PENALTY=1` on both stations: every burst at the same peak). TX_MODEL / TX_PA in
  `summary.env`.
- `connection_policy::selectLadderRungPaprCorrected`: OFDM candidacy and its entry rate are judged
  at the measured MC-DPSK SNR minus the TX PAPR offset; the MC-DPSK rungs keep the measured SNR.
  If the corrected pick leaves OFDM, the best MC-DPSK rung below the OFDM floor is taken.
  `ofdmEntryFloorFor(channel)` is now the single floor lookup (`selectLadderRung` uses it too).
- The offset: `App::noteTxBurstLevelForPapr` measures the station's own CONNECT/CONNECT_ACK and OFDM
  data bursts after TX normalization (EMA per class, leaf mutex: the TX path runs on the main and
  RX threads) and hands the difference to `Connection::setTxPaprOffsetDb` (atomic store; the TX
  path can run inside a Connection callback). Prior before both are measured: 0 for the default
  simulator (average-level normalization), `kPeakNormalizedOfdmBelowMcDpskDb` = 3.4 dB for a
  peak-normalized TX. `ultra_tnc` sets the prior (0 with `--sim-audio`). The responder applies its
  own offset to the peer's CONNECT: both stations run the same waveforms and normalization.
- Knob `ULTRA_PAPR_SNR_CORRECTION` (default on; `0` disables). Turn it off on a bench whose noise
  tracks the signal level (IONOS): there the gap does not reach the receiver's SNR.

**Verification.**
- CTest `TxPaAlcModel` (new): linear below PEP (output = delayed input), overdriven tone held at
  PEP with the predicted Rapp gain, ALC attack/release constants, a 59-tone signal driven 3 dB into
  ALC loses 0.4 dB of PAPR and gains 1.1 dB of average power, chunk invariance, parser, factory.
  `ConnectionPolicy` 443/443 (5 new checks: zero offset = plain ladder at every SNR; the floor
  shifts by the offset on AWGN and Good; below the floor the MC-DPSK pick is unchanged). Full
  `ctest` 110/110.
- GUI gate, AWGN, seed 42, 7.3 Hz, 2 KB, `--tx-model hardware`, correction on vs off:

  | Dial | CONNECT SNR | on | off |
  |---|---|---|---|
  | 15 | 7.4 dB | MC-DPSK, PASS 90 bps | OFDM QPSK R1/4, **FAIL, 0 bytes in 290 s** |
  | 16 | 8.4 dB | MC-DPSK, PASS 90 bps | OFDM, PASS 770 bps |
  | 18 | 10.4 dB | OFDM, PASS 960 bps | OFDM, PASS 980 bps |

  Default simulator AWGN@7 4 KB: PASS 1170 bps (offset 0, pick unchanged). Good@20 21 KB with
  `--tx-model hardware --tx-pa drive_db=3`: PASS 1920 bps.
- **Cost, by design:** at dial 16 the OFDM SNR is about 5 dB, inside the floor's documented 2 dB
  margin (QPSK R1/4 reaches 10 % FER at 4.0 dB; the floor adds 2 dB for the connect estimate and
  the control plane). The corrected pick applies that margin as the default simulator already does
  at dial 5; the margin is the lever to revisit once BUG-ASYNC-ACK-ALWAYS-DROPPED is fixed. Not
  validated on hardware.

## 2026-11-09 — RELEASE: v0.6.0-pre-alpha

Version 0.5.1 -> 0.6.0 in `CMakeLists.txt` (the binaries, TNC `VERSION` reply and OTASim report
it; the last tag was v0.5.2.1 while the build still said 0.5.1). Minor bump because the
over-the-air protocol is not compatible with 0.5.x: turbo data frames and chirp-less group
starts are on by default and not negotiated, so both stations must upgrade. Contents since
v0.5.2.1 (49 commits): the speed stack on by default (`ULTRA_FAST`), MC-DPSK ACK fix, display-sleep
fix, CFO-chain and tone-ACK fixes, clock-drift tracking, OTASim dial and clock offsets, message
restore and idempotent resend, stale-SNR sentinel fixes, CI rework, README rewrite. Validated on
the software channel simulator and CI only; hardware validation and Pi 5 turbo timing pending.

## 2026-11-09 — FIX(sync): in-burst sample-clock-offset tracking (BUG-SCO-NOT-TRACKED-IN-BURST)

**What was broken.** Burst members were sliced at the fixed frame stride from one group-start
sync, so the two soundcards' clock difference accumulated member after member: at 100 ppm each
59 360-sample frame slipped ~6 samples, the FFT window walked late into the next symbol, and member
EVM fell 17.7 -> 10.8 dB across an 8-frame 16QAM R2/3 group (AWGN@20). Pre-existing (also on
`ULTRA_FAST=0`); exposed by the new OTASim `--clock-ppm`. Re-slicing each member from its own LTS
timing estimate is not the fix: that was disabled in May (§14.25) because a faded member's noisy
estimate cut it at a wrong position and lost ~50 % of bursts on Good fading.

**What changed.** `src/sync/sco_tracker.hpp` (`ScoTracker`, header-only): per-group Theil-Sen
line through the members' (nominal distance from the anchor, total timing offset) points; the
session slope is the mean of the last 8 group slopes, applied only when |slope| exceeds 3
standard errors of the between-group spread (or the within-group error if larger) with at least
two groups. A clock offset is the same in every group; a fading channel's mean-delay wander is
not, so it never moves a slice. Decoder: `scoBeginGroup` at the group arm and late join,
`scoAdvanceSlice` at every member advance (stride + round(slope x distance), whole samples),
points after each member's demodulation, reset at session end. `ULTRA_SCO_TRACK=0` measures but
never corrects. INV-SCO-001; map rows; CLAUDE.md OFDM invariants.

**Verification.** CTest `ScoTracker` (100 ppm found and corrected from group 2, -99.5 ppm; a
faded member does not tilt the fit; sign-flipping fading trends never corrected; 0 ppm with
3-sample timing noise: 0 of 160 decisions corrected; guards). ctest 109/109. GUI gate (seed 42,
7.3 Hz): estimates -102.2 +- 1.8 ppm and +98.7 +- 1.1 ppm on AWGN; corrected groups hold member
offsets within ~3 samples and EVM 17.3-18.5 dB through member 8. Deterministic AWGN pairs,
`ULTRA_SCO_TRACK=0` vs default: 50 KB @20 dB -100 ppm 3660 -> 4030 bps (+10 %); 21 KB @20 dB +100
ppm 3170 -> 3490 (+10 %); 21 KB @15 dB -100 ppm 2720 (held 8PSK R2/3) -> 2840 (reaches 16QAM
R2/3); 21 KB @20 dB -100 ppm 3180 = 3180 (its loss is in the first two groups, which stay
uncorrected by design). No drift: AWGN@20 3610 (unchanged), Good@20 3200, Moderate@20 2680, with
zero corrections applied at 0 ppm on AWGN, Good and Moderate.

## 2026-11-09 — FEAT(sim): soundcard clock offset in OTASim (`--clock-ppm`)

**Why.** Every simulated link shared one sample clock, so nothing ever exercised what two real
soundcards do (20-50 ppm apart, cheap USB ones ~100): a burst arrives time-compressed or
stretched and its symbol timing drifts across the burst. Chirp-less group starts and long
16QAM bursts are exactly what that could break, and the rig A/B is weeks away.

**What changed.** `ClockOffsetChannelModel` (`ota_channel_core/models.{hpp,cpp}`): receiver
sample n reads the sender's stream at p0 + n(1 + ppm 1e-6); 32-tap Kaiser windowed sinc, 512
blended phases, position from the absolute output count (chunk-invariant bit-for-bit). It wraps
each receiver's channel model outermost when `ChannelConfig::clock_ppm != 0` (0 = byte-identical).
`SessionConfig::rx_clock_ppm`, `ota_simulator serve --lobby-rx-clock-ppm RX:PPM,...`,
`gui_qso_scenario.sh --clock-ppm P` (BRAVO's clock P ppm fast: ALPHA hears +P, BRAVO -P;
`CLOCK_PPM` in summary.env). Latency starts at a guard (18 samples, plus 900 s of drift for
positive ppm) and drifts by ppm per sample, the reverse link the other way.

**Verification.** New CTest `ClockOffsetModel`: 0 ppm is an exact 18-sample delay; tones at
300/1500/2900 Hz at +-100 and +50 ppm match the time-scaled reference to -86..-110 dB; two clicks
480000 samples apart arrive 479976.00 apart at +50 ppm; random chunking is bit-identical; the
factory wraps only for non-zero ppm; SessionConfig routes per receiver. GUI gate at +-100 ppm
(21 KB, seed 42): all six runs PASS; it found BUG-SCO-NOT-TRACKED-IN-BURST (AWGN@20 3610 -> 3180).

## 2026-11-09 — CHANGE: `ULTRA_FAST` is ON by default; `ULTRA_FAST=0` is the baseline

**Why.** Operator decision (2026-11-09): no stations are deployed, so lockstep wire changes need
no compatibility path, and the rig A/B is weeks away. Everything built and tested from here,
CI included, now runs on the stack that is meant to ship. The rig risk is unchanged and
documented (chirp-less group starts under real ALC/AGC and clock drift; turbo CPU on a Pi 5).

**What changed.**
- `include/ultra/fast_profile.hpp`: `fastProfileEnabled()` is true unless `ULTRA_FAST=0`. Member
  knobs still win when set (`ULTRA_BURST_ACQ=chirp`, `ULTRA_LATENT_ANCHORS=july`,
  `ULTRA_DATA_FEC=ldpc`, `ULTRA_RATE_EVM=0`, `ULTRA_OFDM_FLOOR_AWGN_DB=8`).
- Tests: WaveformPolicy and ConnectionPolicy check the AWGN boundaries against the active floor
  (`ofdmEntryFloorAwgnDb()`); LatentRateController pins the 2026-07 set in its 2026-07 ordering
  test; ConnectionAdaptive's 6/8-geometry reference is seeded with `latentSeedXForRung` like
  production. ConnectionAdaptive (`ULTRA_FAST=0`) and BurstStaleGeometry
  (`ULTRA_BURST_ACQ=chirp;ULTRA_DATA_FEC=ldpc`) encode pre-flip contracts and are pinned to the
  baseline arm through ctest `ENVIRONMENT` (gap filed as BUG-TEST-GAP-FAST-DEFAULT).
- Docs: map rows 🟡 -> 🟢 for the five members and the umbrella, INV-FAST-001, R19 (defaults
  flipped, deletion still blocked on the rig A/B), CLAUDE.md (Mode 2 sync, AWGN floor, speed stack).

**Verification.** ctest 107/107 with the new default AND 107/107 with `ULTRA_FAST=0`. GUI gate,
21 KB, 7.3 Hz, seed 42, no environment variables: Good@20 PASS 3060 bps, AWGN@20 PASS 3610
(16QAM R2/3 both; `ULTRA_FAST=1` seed 42 gave 3080 / 3620), Moderate@20 PASS 1850 on 8PSK R2/3
(`ULTRA_FAST=1` seeds 42-46 ranged 1660-2440; same code path, the seeded fading gate is not
run-to-run deterministic); `ULTRA_FAST=0` Good@20 PASS 1710 on
QPSK R2/3 with a chirp before all 11 groups (the old default measured 1700). Concurrent
`gui_qso_scenario.sh` runs from one checkout kill each other's GUIs (the script `pkill`s
`$ROOT/build/ultra_gui` at start); parallel runs need isolated roots.

## 2026-11-09 — FIX(ci): GitHub build red on every job; CI 1 h 39 min -> optimized tests, ccache, saved vcpkg cache

**What was broken.** Run 42605639627 (the push of the 2026-11-08/09 work) failed on all five
jobs, and each run took 1 h 39 min:
- `TurboCodec` failed on Linux, macOS, ASan and coverage: its "table generation < 250 ms" check
  is a property of the optimized generator (16.7 ms at K = 7712 in Release on an M-series Mac),
  but CI ran it unoptimized (535 ms). The tables were right: every pinned digest matched.
- Windows did not compile `test_frame_structure_detector.cpp`: raw `setenv` (C3861; MSVC has no
  POSIX `setenv`). `tests/env_compat.hpp` exists for exactly this.
- Time: the four Monte-Carlo calibration tests ran unoptimized (MCDPSKSnrCalibration 16 min
  Linux, 23 macOS, 27 ASan; with EVMSnrCalibration, ToneBurstAckWatterson and
  OFDMSnrCalibration 78 % of the Linux test time). Windows spent 89 min building gRPC from
  source in vcpkg (cache miss after a runner-image vcpkg update), then failed in a later step,
  and the post-job cache save, which runs only on job success, threw that build away, so the
  next run would start cold again. The bundle build waited for every test job.
- Found on the way: five assert()-based tests (AudioPacket, AuthAllowlist, ChannelBusyDetector,
  AudioPlaneOrdering, SessionHalfDuplexBlackout) were not on the `-UNDEBUG` list, so in the
  local Release build their asserts compiled away and they passed without checking anything.

**What changed.**
- `tests/test_turbo_codec.cpp`: the 250 ms bound applies only to optimized, uninstrumented
  builds (`__OPTIMIZE__` or MSVC non-`_DEBUG`, no sanitizer, no `ULTRA_COVERAGE_BUILD`); other
  builds print the time. The digest checks run everywhere.
- `tests/test_frame_structure_detector.cpp`: includes `env_compat.hpp`.
- `tests/CMakeLists.txt`: `add_compile_options(${ULTRA_TEST_ASSERT_OPTION})` for the whole tests
  directory (test asserts live in every build type; production targets keep NDEBUG); the four
  calibration tests get label `slow`; under `-fsanitize=` every explicit per-test TIMEOUT (a hang
  guard sized on optimized/Debug runs) is scaled 4x. First CI run of this change: BurstStaleGeometry
  (4 s Release) took 180.07 s under ASan against its 180 s guard and timed out; it had passed at
  177 s the run before.
- `scripts/coverage_report.sh`: builds at `-O1` (front-end source-based counters do not depend on
  the optimization level) and defines `ULTRA_COVERAGE_BUILD`.
- `.github/workflows/build-matrix.yml`: test jobs build Release (what ships and what the local
  gate runs); ccache on Linux/macOS through actions/cache; Linux `--parallel 4` (public-repo
  runners are 4 vCPU / 16 GB; the `--parallel 2` caps dated from the 7 GB runner), macOS 3;
  Windows uses the release-only `x64-windows-release` vcpkg triplet for target AND host
  (`--host-triplet`, `VCPKG_HOST_TRIPLET`; one release build per package instead of debug +
  release — a host left at the default x64-windows makes gRPC/protobuf/abseil build twice, which
  run 42622892678 hit: still in the cold install after 75 min), `/MP` with `--parallel 2`, saves
  the vcpkg cache right after the install (`packaging/package_operator_bundle.sh` now searches
  `installed/$VCPKG_TRIPLET` first — it hard-coded `x64-windows` and failed "SDL2 runtime DLL was
  not found" in run 42635197212), and skips the 5-min
  disk cleanup on a warm cache; the sanitizer job skips label `slow` (their code paths run under
  ASan in the faster MC-DPSK / OFDM / tone-ACK tests); the bundle build no longer waits for the
  tests (the tag release still needs every job). (A docs-only push filter was tried and removed
  the same day: a commit without a run shows no status, so main looked unbuilt.)

**Verification.** Local Release `ctest --test-dir build -j8`: 107/107 pass in 172 s, including
the five tests whose asserts are now live; the slow four take 26-88 s optimized.
`actionlint .github/workflows/build-matrix.yml` clean. CI, warm caches (run 42649159224, all green):
13 min 44 s wall clock (was 1 h 38 min and red; the last green runs took 1 h 13-1 h 26):

| job | before (run 42605639627) | after (warm) |
|---|---|---|
| Test linux / macos / windows | 21.5 / 33.5 / 98.5 min (red) | 3.3 / 5.6 / 13.7 min |
| Sanitizer / Coverage | 44.8 / 36.5 min (red) | 11.9 / 6.8 min |
| Build linux / macos / windows | waited for tests, then ~4 / 3 / 12 | 0.8 / 1.7 / 5.8 min, in parallel |

A cold Windows vcpkg cache (after a runner-image vcpkg/MSVC update or 7 days unused) costs one
~53-70 min gRPC build, saved immediately; every later run restores it.

## 2026-11-09 — FEAT: measured AWGN OFDM entry floor (6 dB) in `ULTRA_FAST`; `ULTRA_OFDM_FLOOR_AWGN_DB`

**Why.** The AWGN OFDM entry floor (8 dB, "floor likely lower" in its own comment) sends 5-8 dB
AWGN links to MC-DPSK at 45-90 bps although OFDM QPSK R1/4 on the current PHY reaches 10 % FER at
4.0 dB (2026-11-08 production-geometry sweep). At AWGN@8 the connect reading falls 7.8 or 8.0 dB,
so the same channel ran at 90 bps or 1160 bps by coin flip.

**Measured** (`tools/gui_qso_scenario.sh`, 4 KB, 7.3 Hz, 3 seeds unless noted):

| cell | 8 dB floor (default) | floor lowered |
|---|---|---|
| AWGN@7 | 90 bps (MC-DPSK DQPSK R1/4) | 700-710 (5.5 dB floor, QPSK R1/2); 1150-1170 with `ULTRA_FAST` (2 seeds) |
| AWGN@6 | FAIL 3/3: MC-DPSK DBPSK R1/4 too slow for 4 KB in 480 s (0 ACKs dropped) | 510-720 (5.5 dB floor); 1040-1060 with `ULTRA_FAST` |
| AWGN@5 | — | 490-640 (4 dB floor, 3/3); `ULTRA_FAST` 1030 and one FAIL (every ACK lost to BUG-ASYNC-ACK-ALWAYS-DROPPED) |
| AWGN@4 | — | 4 dB floor: 2 seeds read < 4 and took MC-DPSK (PASS 90); one entered OFDM and stalled after a R1/4 -> R1/2 climb |

**What changed** (`waveform_selection.hpp`, `connection_policy.hpp`). `ofdmEntryFloorAwgnDb()`
feeds both entry decisions: `ULTRA_OFDM_FLOOR_AWGN_DB` if set, else 6 dB under `ULTRA_FAST`
(`kOFDMEntryFloorAwgnMeasuredDb` = the 10 %-FER point + 2 dB for the connect estimate and the
control plane), else the unchanged 8 dB. Default behaviour is unchanged.
`include/ultra/fast_profile.hpp` lists the new member. KNOWN_BUGS: BUG-ASYNC-ACK-ALWAYS-DROPPED
(the async-ACK hold drops every ACK without completed-turn provenance — why the floor is 6, not 5).

## 2026-11-09 — FIX: every MC-DPSK file ACK was dropped by listen-before-ACK (BUG-MCDPSK-ACK-DROPPED)

**What was broken.** MC-DPSK file transfers (the mode below the OFDM floors) could not complete:
the receiver decoded every frame and requested its tone ACK, and the frontend dropped every one
(`LISTEN-BEFORE-ACK: ... ACK DROPPED (RTO covers)`, 28 per run), so the sender retried each frame
to its cap (`SR-ARQ: Frame seq=0 failed after 10 retries`). It was filed in August as
BUG-MCDPSK-AWGN8-BIMODAL-HANDSHAKE: at AWGN@8 the handshake SNR reads 7.8 or 8.0 dB around the 8 dB
OFDM entry floor, and only the MC-DPSK picks failed. **Mechanism:** an MC-DPSK burst carried no
physical-end marker and MORE_FRAG only means "the file continues", so the decoder learned the turn
had ended ~0.9 s after the last frame (no continuation header) — after that frame's ACK was already
requested. Without completed-turn provenance the ACK is asynchronous: `shouldDeferToneBurstAck`
defers it on decoder RX evidence held for `kDescriptorLostReverseTxHoldMs` (13 s), and its 2.5 s
deadline always finds that evidence fresh, so it is dropped. The sender's own TX recording held no
tone ACK at all (`measure_ack_staircase scan` + a tone-energy scan of `bravo_tx.f32`).

**What changed.** Sender: `streaming_frame_policy::shouldStampPhysicalBurstEnd` marks the last
frame of EVERY MC-DPSK DATA turn with the CRC-protected `PHYSICAL_BURST_END` (multi-frame bursts via
`encodeBurstLight`; singletons in `Connection::flushBurstBuffer` on a private wire copy — the ARQ's
logical frame stays byte-stable). Receiver: `hasMcDpskTurnEndMarker` sets
`DecodeResult::physical_turn_complete` for a marked frame on both MC-DPSK delivery paths (first
frame and continuation), and the decoder no longer waits for a continuation after it; the ACK then
rides the existing completed-turn path. OFDM is unchanged. An old receiver ignores the marker; an
old sender sends none (old behaviour). INV-ACK-TURN-001.

**Verification.** `tools/gui_qso_scenario.sh`, AWGN@7 (→ MC-DPSK DQPSK R1/4), 2 KB, seed 42, 7.3 Hz:
old build FAIL (28 ACKs dropped, 27 retransmissions, 0 bps) vs fixed build PASS (0 dropped, 0
retransmissions, 90 bps). AWGN@8 seeds 42/43/44, all on MC-DPSK: 3/3 PASS (two had failed on that
path in the broad matrix). 21 KB at AWGN@7: 33 ACKs received, 0 retransmissions (the run is simply
long at R1/4). OFDM AWGN@20: 1720 bps, unchanged. `StreamingFramePolicy` 81/81 (MC-DPSK stamping
and receiver rule), `StreamingMCDPSK` updated to expect the marked wire copy; full ctest 107/107.

## 2026-11-09 — FIX: `ultra_gui` froze its receiver while the display slept (BUG-GUI-DISPLAY-SLEEP-STALL)

**What was broken.** The GUI drains RX audio into the modem from its render loop, and with vsync
on, SDL's Cocoa backend waits for every swap on a CVDisplayLink — which stops while the display
sleeps. An unattended station's receiver therefore stopped (main thread
parked in `Cocoa_GL_SwapWindow -> SDL_CondWait`, "Display Asleep: Yes"; 2026-11-08). (A batch of
`freeze_guard` failures at 01:40 on 2026-11-09 was NOT this: 16 GUIs launched at once behind a
locked screen took ~10 s to create their windows and missed the gate's 12 s liveness check; a
locked — not sleeping — screen does not stall the old binary either. The batch runner now
staggers lane starts.)

**What changed** (`src/gui/main_gui.cpp`). Swap interval 0 on the GL path, no
`SDL_RENDERER_PRESENTVSYNC` on the software path, and the main loop paces itself at ~60 Hz
(`SDL_GetPerformanceCounter` + `SDL_Delay`), so nothing on the RX path waits on the display.
INV-GUI-LOOP-001.

**Verification.** `tools/gui_qso_scenario.sh --channel awgn --snr-db 20 --seed 42 --cfo-hz 7.3
--file-kb 21` PASS at 1720 bps, the same goodput as the vsync build (the modem's timing is
untouched). A/B with the display ASLEEP for both runs (`pmset displaysleepnow`; gate copy holding `caffeinate -ims`, i.e. without waking the display): vsync build FAIL, 0 bps, no audio fed; fixed build PASS 1720 bps.

## 2026-11-09 — FEAT: effective-SNR rate selection (`ULTRA_RATE_EVM`), the `ULTRA_FAST` speed profile, structure-mode switch pricing

**Measured finding.** A burst data frame decodes iff its decision-directed EVM SNR (the
demodulator's own gain-corrected constellation scatter) clears a per-rung threshold, and the
threshold does not depend on the channel: QPSK R2/3 6.5 dB on ITU Good vs 6.3 on Moderate, 8PSK
R2/3 9.55 vs 9.45 (7131 GUI-gate frames; 10-90 % in 1-1.5 dB). In the channel-SNR domain the same
rungs differ by 2-4 dB between the classes. The EVM already contains fading, Doppler-induced
estimation error and implementation loss, so no channel classifier is needed: per-frame measured SNR against per-level thresholds plus an
outer-loop margin (standard outer-loop link adaptation), no classification. `docs/EVM_RATE_SELECTION_2026_11_08.md`.

**What changed.**
- `src/protocol/evm_rate_selector.hpp` (new): per-rung counterfactual success over the last 20
  frames' EVM, `P_r = mean logistic(3 /dB (e - eta_r - m))`; eta per rung and per data-frame FEC
  (LDPC table measured with the harness, turbo shifted by its measured gain, both cross-checked
  on GUI frames); a common-mode outer-loop margin m moved only by UNPREDICTED losses (a fade the
  frames' EVM predicted does not move it); a time-to-finish objective (exact expected time to
  deliver the remaining bytes, tail rounds included) for the full mode.
  `ULTRA_RATE_EVM=1` (FULL: the selector decides) or `=climb` (CLIMB: the latent controller
  decides; the selector may only lift its pick to a rung predicted to decode >= kCapProb of the
  recent frames). Plumbing: decoder `getLastGroupEvmSnrFrames` -> `ModemEngine` ->
  `modem_protocol_binding` -> `Connection::setBurstFrameEvms` -> latent path of
  `updateRxAuthorityCommand`.
- `connection.cpp`: with structure acquisition the latent selector no longer prices a
  descriptor-switch anchor (`flushBurstBuffer` never sends one in that mode) — a phantom ~25 %
  switching penalty that kept the controller off 16QAM R2/3.
- `include/ultra/fast_profile.hpp` (new): `ULTRA_FAST=1` sets the defaults of
  `ULTRA_BURST_ACQ=structure`, `ULTRA_LATENT_ANCHORS=measured`, `ULTRA_DATA_FEC=turbo` and
  `ULTRA_RATE_EVM=climb`; any member knob set explicitly wins. Lockstep, both stations.
- `tools/measure_ack_fer.cpp`: `--frame-log PATH` writes `evm_db,has_evm,pass` per frame.
- `LatentRateController::RungGeometry::frame_airtime_s` (partial-round pricing).

**Rejected (measured, reverted or kept off).**
- Renewal pricing of the latent controller (each rung's long-run rate under the protocol's own
  re-anchor rule, switch anchor charged once): GUI Good@20 -3 %, Good@15 -5 %, Moderate@20 -7 %
  against the shipped pricing; reverted. It left a lossy 8PSK R2/3 for QPSK R2/3, which then
  lost ~20 % of frames in the same fades — a channel-SNR model over-predicts the lower rung
  inside a fade; the shipped incumbent bias was hedging that.
- `ULTRA_RATE_EVM=1` (full selector), long-run or time-to-finish objective: AWGN@20 +12 % but
  Good@20 -11..-15 % against the latent controller. Its forecasts are calibrated on average
  (8PSK 0.92 -> 0.97 realized, 16QAM 0.80 -> 0.73) but it climbs right after a strong spell of the
  20-frame window, and the next group is on average worse (regression to the mean); the
  posterior's long memory does not chase. Kept as an experiment; CLIMB is the shipped use.

**GUI gate** (21 KB, 7.3 Hz dial offset, seeds 42-46, mean bps; every run PASS, CRC-clean):

| arm | Good@20 | Good@15 | Moderate@20 | AWGN@20 |
|---|---|---|---|---|
| A default | 1700 | 1526 | 1668 | 1720 |
| B measured anchors | 2154 | 1648 | 1572 | 2660 |
| C B + structure acq | 2868 | 2138 | 1870 | 3220 |
| D C + turbo | 2782 | 2448 | 2304 | 3218 |
| E3 C + EVM climb | 2952 | 2150 | 1918 | 3620 |
| F3 D + EVM climb = `ULTRA_FAST` | 2880 | 2556 | 2114 | 3618 |
| G measured + turbo (chirp mode) | 2302 | 1914 | 1680 | 2660 |

**Broad matrix, `ULTRA_FAST=1` vs default** (same gate, seeds 42-46, the fixed GUI build):

| cell | default | `ULTRA_FAST=1` | |
|---|---|---|---|
| Good@12 | 1002 (1 timeout: stuck on QPSK R2/3) | 1724, 5/5 PASS | +72 % |
| Good@25 | 1710 | 3142 | +84 % |
| Moderate@15 | 1226 | 1656 | +35 % |
| Moderate@25 | 1694 | 2490 | +47 % |
| AWGN@12 | 1670 | 2930 | +75 % |
| AWGN@8 | 702 (2/5 FAIL) | 936 (3/5 FAIL) | pre-existing |

Every AWGN@8 failure in both arms is BUG-MCDPSK-AWGN8-BIMODAL-HANDSHAKE: the connect reading falls
7.8 or 8.0 dB on the 8 dB OFDM entry floor; at 7.8 the link takes MC-DPSK DQPSK R1/4, whose file
transfer then hard-fails at ~344 s. The profile changes neither the connect decision nor MC-DPSK;
when the link comes up in OFDM it doubles the default (2320-2360 vs 1160-1180 bps).

**Shipping state.** Defaults unchanged. The biggest contributor, chirp-less group starts, is
rig-dependent (real ALC/AGC settling, CFO drift between groups) and per the sim-only decision
ships default-off; the profile keeps the rig A/B to one switch on both stations. Rig A/B:
`ULTRA_FAST=1` vs default, interleaved, MPG@20 and MPM@20, n >= 8 pairs.

**Tests.** New `EvmRateSelector` (29 checks: margin visible from any rung, rung-independent fades,
outer loop moves on calibration error only, window/readiness, time-to-finish exactness and
monotonicity, climb rule, threshold ordering). Targeted ctest subset (LatentRate, EvmRate, Turbo,
ConnectionAdaptive, ConnectionPolicy, FrameStructure, StreamingDecodePolicy, SyncController) 9/9.
Full `ctest --output-on-failure -j4`: 107/107 pass (TNCSession disabled by project configuration).

## 2026-11-08 — FEAT: latent rate-controller anchors re-measured on the current PHY (`ULTRA_LATENT_ANCHORS=measured`, opt-in)

**Why.** The latent controller's per-rung thetas (50 %-FER points; only their SPACING matters)
were 4 rungs measured on the 4-CW / LONG-CP harness before the measured-noise LLRs and the CFO
fixes, plus 5 derived at 5 dB per QPSK code rate. Its effect in the GUI gate: at 20 dB the
controller never left QPSK R2/3 on ANY channel (R2/3 successes saturate the likelihood at x =
17.5, the old 8PSK switch point).

**Measurement** (`docs/LATENT_ANCHOR_MEASUREMENT_2026_11_08.md`, data
`docs/data/latent_anchor_sweep_2026_11_08.csv`, `tools/latent_anchor_sweep.py` +
`tools/latent_anchor_fit.py fit|best|sim`): 9 rungs x Good/Moderate/AWGN x 9 SNR x 6 seeds x 24
frames, production geometry, 7.3 Hz CFO. Good thetas 4.9 / 7.3 / 10.3 / 12.3 (QPSK R1/4..R3/4),
14.7 / 17.1 (8PSK R2/3, R3/4), 13.7 / 17.8 / 22.0 (16QAM R1/2..R3/4); slopes 0.37-0.49 (median
0.41). QPSK code rates sit 2-3 dB apart on fading, not 5; dense rungs gained 2.5-3.4 dB; 16QAM
R1/2 beats 8PSK R2/3 by 1 dB at equal bits/carrier. The new table's argmax reproduces the
measured best-rung switches on Good (11.5 / 16.0 / 19.5 dB vs measured 11.9 / 15.8 / 19.8; old
10.0 / 17.0 / 22.5). Moderate spreads the dense rungs 2-4 dB further and adds 17-31 % floors.

**What changed** (`src/protocol/latent_rate_controller.hpp`, `connection.cpp` seed site).
- `ULTRA_LATENT_ANCHORS=measured` (default OFF) switches, as one set, the measured theta table,
  slope 0.41 and an anchor-consistent prior seed (`latentSeedXForRung`: theta(pick) +
  logit(0.9)/slope — the ladder picks a rung it expects to work, not its 50 % point; the old seed
  rule was written for relative thetas and is kept for the default set).
- `best()`: when EVERY rung is predicted dead, command the most robust one instead of none (which
  made the caller hold the incumbent). Unreachable with the default set (its R1/4 theta keeps it
  alive to x ~ -8); reachable below x ~ -0.5 with the measured set.

**GUI gate** (21 KB, 7.3 Hz, seeds 42-46, all 60 runs PASS): measured set vs default — Good@20
2154 vs 1700 (+26.7 %, 5/5, t 3.7), AWGN@20 2660 vs 1720 (+54.7 %), Good@15 +8 % (n.s.),
Moderate@20 −5.8 % (2/5, n.s., 5 craters vs 0 — over-commit to 8PSK R2/3 where the Good thetas
over-state it). The measured table WITHOUT the seed regressed every cell (−2 .. −9 %; the slower
R1/2 exit arms the startup probe, whose failure pins R1/2 for the QSO). Opt-in until a rig A/B;
BUG-LATENT-CLASS-SPACING filed for the Moderate fix (class-aware thetas). Tests:
`LatentRateController` 57/57 (default ordering + measured ordering + all-dead fallback),
`ConnectionAdaptive`, ctest 106/106.

## 2026-11-08 — FIX: tone-ACK timing candidates — a Costas alias in the payload hid a clean ACK (BUG-TONE-ACK-CLEAN-MISS)

**What was broken.** GUI gate Good@15 s42: the group-42 ACK was missed in 4 of 13 runs (old and
new detector alike), one RTO each, with a clean 408 ms burst in the armed window and no monitor
log line. The candidate gate was 3x the window AVERAGE of the Costas statistic. The monitor's
12 ms tail window is only 27 % longer than the burst, so the average IS the ACK's energy and the
gate admitted only the global maximum; group 42's payload contains 0 1 3 2 at symbols 5-8, and
when a slow fade left the preamble ~1 dB below that alias, the ACK decoded 5 symbols late and
failed CRC on every pass. ~10 % of payloads contain the sequence. (The first reading of the
recording — "60 ms of audio missing in transport" — was this 5-symbol mis-timing.)

**What changed** (`tone_burst_detector.cpp`, `tone_burst_ack_monitor.cpp`). Timing candidates are
the LOCAL MAXIMA of the coarse statistic (one per lobe; aliases are >= 4 symbols from the
preamble, lobes +-1 symbol), tried strongest first while above the caller's ABSOLUTE floor — the
monitor passes `min_peak_fraction` x `idealCostasPeak`, the gate it already applied after decode
— within the existing distinct-candidate budget (INV-TONE-ACK-004). Maxima matter as much as the
floor: ranking all coarse offsets let the alias lobe's slope points (each refining to a distinct
offset) spend the budget first. Forensics added: `gui_qso_scenario.sh --record` (-rec on both
stations), `measure_ack_staircase analyze FILE START MS GROUP ...` (replay one ACK, per-symbol
tone powers per subband vs the expected sequence) and `scan FILE MS` (decode every ACK in a
recording); the tool now searches with the production 32-sample step and floor.

**Verification.** New `ToneBurstAckRoundTrip` case (aliased payloads, preamble 1 dB down,
monitor tail-window geometry): old gate 0/4 (offset error exactly 2880 = 5 symbols), floor
without maxima 3/4, final 4/4; both recorded GUI windows replay to group 42 CRC-OK. CPU: on noise
the floor admits no candidate, so an armed pass no longer decodes a noise candidate — 0.8 ms
(diversity, uncertified prior), 4.7 ms worst case (no prior, ±50 Hz). `measure_ack_staircase`
(diversity, production search): AWGN 12 ms 78.5 → 90.8 % at −2 dB and 99.8 → 100 % at 6 dB (the
constant 1-in-400 high-SNR floor was this alias), 25 ms 63.5 → 84.0 % at −6 dB; Good 12 ms
96.2 → 97.8 % at 6 dB (1000 trials) — the staircase edges are unchanged on the 2 dB grid, so the
table stays (now slightly conservative). GUI gate: the failing scenario 6/6 with no miss (was
4/13 missing); the 8-scenario batch 8/8 PASS with ZERO missed ACKs (108/108; both previous
batches lost 2), goodput 8530 vs 8230 bps over the six paired scenarios (+3.6 %). ctest 106/106.

## 2026-11-08 — FIX: tone-burst ACK — frequency diversity, carrier-offset prior, scannable staircase (BUG-TONE-ACK-RETURN-LOSS-ON-FADING + 2 latent defects)

**What was broken.** The GUI gate occasionally lost a tone-burst ACK on ITU Good@15-20 although
the receiver delivered the group and transmitted the ACK; each loss is a full RTO (~16-20 s).
Measuring the ACK in isolation (`tools/measure_ack_staircase`: real encoder → Watterson →
production `detectAndDecode`, 400-1000 trials per cell) found three mechanisms:

1. *Single-branch fading floor.* The 4-FSK ACK occupies 225 Hz, so on a two-path HF channel it
   fades as ONE Rayleigh branch: its loss stops falling with SNR. Single-tone 12 ms ACK: Good
   2.6 % at 12 dB, 1.1 % at 14 dB; Moderate 1.5 % at 20 dB, 1.0 % at 22 dB.
2. *No carrier-offset tolerance.* The detector probed the four tones at fixed frequencies; the
   Goertzel main lobe is 2/T wide, so a dial offset of 7.3 Hz cost the 100 ms rung > 6 dB and the
   200 ms rung > 8 dB, and 20 Hz cost the 25 ms rung > 4 dB and decoded nothing at 50-200 ms at
   0 dB (AWGN). Invisible until the simulator applied a dial offset (today's CFO work); the
   staircase sweep itself ran with `cfo_enabled = false`.
3. *Unscannable staircase floor.* `symbolMsForSNR` returned 200 ms below 0 dB (fading) / −8 dB
   (AWGN), but the production monitor scans 12/25/50/100 ms and its buffer (172,800 samples)
   cannot hold a 200 ms burst (326,400): every such ACK was a guaranteed miss.

**What changed.**
- *Frequency diversity* (`tone_burst_constants.hpp` `kToneFreqHzDiversity`, encoder, detector,
  monitor; `ULTRA_TONE_ACK_DIVERSITY`, default ON, `=0` opts out — WIRE CHANGE, lockstep). Every
  symbol is sent on subband A (2400-2625 Hz) and simultaneously on subband B 1325 Hz below
  (1075-1300 Hz), half amplitude each so the PEAK is unchanged; the detector square-law combines
  |X_A|² + |X_B|² per tone (the optimal non-coherent combiner for equal branches). The offset is
  derived: two-path branch power correlation cos²(π Δf τ), minimax over the ITU-R F.1487 delays
  (0.5/1/2 ms) on the 25 Hz grid with B inside a 300-2700 Hz passband and clear of A; 675 and
  1325 Hz tie exactly (all ITU delays are multiples of 0.5 ms), the larger wins (faster
  decorrelation below 0.5 ms, IMD3 out of band). Worst correlation 0.27 (Moderate). The monitor's
  ideal-peak reference scales by 1/√2. The half-duplex ACK slot owns the band, so the second
  subband costs no airtime.
- *Carrier-offset prior* (`ToneBurstDetector::setFrequencyPrior`, `ToneBurstAckMonitor::
  setFrequencyPrior`, `StreamingDecoder::feedAudio`). The ACK rides the reverse link, whose dial
  offset the decoder's `CFOTracker` holds from the peer's last chirp. The detector probes every tone
  at f + prior on a 1/(2T) grid (half a bin: worst scalloping −0.91 dB) spanning the prior's
  uncertainty: 0 if pilot-certified, the dual-chirp multipath-phantom bound τ_max × chirp_rate / 2
  = 4.8 Hz (2 ms ITU Poor) if uncertified, ±50 Hz (the acquisition spec) with no estimate. Logged
  at arm (`cfo_prior=` `cfo_halfwidth=`) and per detection (`cfo=`).
- *Staircase* (`kStaircaseSymbolMs` = the monitor scan set, INV-TONE-ACK-001; floor 100 ms) with
  edges RE-MEASURED for the diversity ACK at equal peak (95 % decode, +2 dB margin; fading column
  = worst of Good/Moderate): fading 12 ms ≥ 10 dB, 25 ms ≥ 6, 50 ms ≥ 4, else 100 ms; AWGN
  12 ms ≥ 2, 25 ms ≥ −2, 50 ms ≥ −4, else 100 ms (was fading 12/4/0 → 12/25/100/200 ms, AWGN
  −2/−6/−8). The dead `kFastAckEdgeAwgnDb` / `kFastAckEdgeFadingDb` (18/16 dB) are removed.
- *Detector CPU* (`tone_burst_detector.cpp`). Diversity doubled the Goertzel work of an already
  heavy sweep (one fresh Goertzel per 32-sample offset): 17.6 → 34.9 ms per armed pass on a
  desktop core, risky on the Pi 5 (a 2026-07-04 monitor CPU growth once put its decode thread 19 s
  behind live). The coarse sweep now builds GRID PREFIX SUMS per probed frequency (Goertzel
  recursion in double, one complex extraction per gcd(step, N) grid point) so each window DFT is a
  difference of two prefix values, and the fine sweep slides the Costas-window DFTs one sample at a
  time: **3.4 ms per pass with diversity** (3.8 ms with the uncertified-prior search, 8.3 ms
  worst case with no prior and ±50 Hz) — every case cheaper than the old single-tone detector.
  Magnitudes equal the per-window Goertzel to rounding (`measure_ack_staircase bench`).
- *Gate script.* `tools/gui_qso_scenario.sh` always runs `caffeinate -dimsu -w $$`: it skipped the
  call whenever any caffeinate was running, and with the display asleep `ultra_gui`'s vsync swap
  blocks and both stations stop feeding audio (BUG-GUI-DISPLAY-SLEEP-STALL, filed open).
- *Tool.* `measure_ack_staircase [trials] [fading_only] [snr_lo] [snr_hi] [diversity]
  [rungs] [cfo_hz] [prior_err_hz] [prior_halfwidth_hz]`, Moderate sweep, `bench [halfwidth]`.

**Measured (measure_ack_staircase, equal peak, decode success).**
| | single-tone | two-subband |
|---|---|---|
| Good 12 ms @12 / @16 dB | 97.4 % / 99.3 % | 99.9 % / 100.0 % |
| Moderate 12 ms @12 / @20 dB | 96.5 % / 98.5 % | 99.0 % / 99.9 % |
| AWGN 12 ms 95 % edge | −2 dB | 0 dB (the ~3.5-4 dB diversity cost, below every operating point) |

With a 20 Hz dial offset and a prior 3 Hz wrong (±4.8 Hz search): 25 ms at −4 dB 95.0 % (0 Hz:
95.2 %; no prior: 6 %); 100 ms at −10 dB 91 % (0 Hz: 97 %; no prior at 0 dB: 0 %).

**Simulator caveat.** OTASim normalizes every burst to the same in-band RMS, so in the GUI gate
the two-subband ACK gets back the 3 dB its equal-peak construction costs on a PEP-limited radio
(the gate flatters diversity); the staircase tool keeps equal peak and is the authority. On a real
radio both ACK forms also enjoy a PAPR advantage over the OFDM data whose SNR selects the rung
(two-tone 6 dB vs OFDM ~10 dB at the same PEP), so the table is conservative there.

**Tests.** `ToneBurstAckPayload` (`constants_sanity`: subband placement, main-lobe clearance,
IMD3 out of band, the minimax derivation; `symbol_ms_staircase`: new edges, every return value
scannable, monotonic, fading never looser than AWGN); `ToneBurstAckWatterson` (5 `cfo_*` cells:
no prior 4/20, exact / 3 Hz-off prior 20/20, ±50 Hz search 20/20 and 19/20 at +45 Hz);
`StreamingDecoderToneBurstMonitor` (the tracked CFO reaches the detector with the right SIGN:
+7.3 Hz 100 ms ACK at −4 dB, tracker +7.3 → 10/10, −7.3 → 0/10). ctest 106/106.

GUI gate (`gui_qso_scenario.sh`, 21 KB, CRC-checked), final build, 8/8 PASS incl. −23.5 Hz and
AWGN@12; six scenarios paired against the old behaviour (`ULTRA_TONE_ACK_DIVERSITY=0` on the
pre-change binary): goodput 8300 vs 8230 bps summed (+0.9 %, a wash — ACK losses are ~1 % events
and ~90 ACKs per arm cannot resolve them; 2 misses per arm). Good@15 s43 1290 vs 1140 bps
(the new table keeps 12 ms ACKs at snr_used 10-12, where the old one sent 25 ms). The two
remaining misses: a Moderate ACK whose Costas preamble fell in a deep two-subband fade, and an
unexplained miss of a clean ACK that also occurs with the old code (BUG-TONE-ACK-CLEAN-MISS,
`ULTRA_TONE_ACK_TRACE` added). Detected-ACK log now carries `cfo=` (Moderate run: −9.70 Hz prior
against a −7.3 Hz truth = the predicted ~2.4 Hz dual-chirp phantom).

## 2026-11-08 — FIX: the CFO chain, made correct for a REAL dial offset (6 defects) + the simulator now applies one

**Why now.** Every GUI-gate run until today had exactly 0 Hz carrier offset on both links
(`ota_channel_core` forced `cfo_hz = 0`). Real SSB transceivers are almost never within a Hz of
each other, so the whole chirp → LTS → pilot → feedback chain was never exercised the way a radio
pair exercises it. Giving OTASim a real dial offset (`gui_qso_scenario.sh --cfo-hz D`) exposed
defects at every stage; each was then localized with a genie arm (`ULTRA_DIAG_FORCE_SYNC_CFO`,
sync CFO forced to the simulator's true value) and fixed from first principles.

**Simulator fidelity.** `FrequencyShiftChannelModel` (ota_channel_core): streaming 4097-tap
band-limited Hilbert pair + continuous rotation, chunk-invariant bit for bit, image < −100 dB from
141 Hz up (CTest `ChannelCoreModels`). `ota_simulator serve --lobby-rx-cfo-hz "BRAVO:D,ALPHA:-D"`;
`--cfo-hz 0` (default) creates no wrapper ⇒ the 0 Hz path is unchanged. `WattersonChannel::
applyCFO` is block-wise (one FFT per call, circular at every edge) and stays unused by OTASim.
`measure_ack_fer --cfo-hz` drives the harness channel's per-burst TX CFO.

**The defects (each invisible at 0 Hz):**
1. *LTS seed gate (BUG-LTS-CFO-SEED-GATE).* The LTS correction was gated on `|chirp CFO| ≥ 0.75 Hz
   || across-carrier CV < 0.20`; pre-correction hands the demod 0 Hz (seed branch dead) and CV is
   ~0.52 on any Rayleigh channel ⇒ a dual-chirp multipath PHANTOM (up to delay_spread/(2·10 Hz⁻¹),
   2.4 Hz on Moderate) was never corrected. Replaced by `src/ofdm/lts_cfo_update.hpp`: correct
   K·r only for an UNCERTIFIED prior and a significant residual (t₍ₙ₋₁₎ quantile of the 3σ level,
   σ_r from the across-carrier coherence; K = P/(P+R), P from the CP-bounded phantom). Harness,
   Moderate QPSK R1/2 @20/26: 14.6 % / 17.4 % → **0.0 % / 0.0 %** (genie 0 / 0).
2. *Certification of a clamped value.* A CRC-valid control frame ingested its CFO through the 2 Hz
   per-update drift clamp and then certified the clamped intermediate (an LTS-corrected 2.7 Hz
   phantom stored as 0.7 Hz) ⇒ the group's DATA frames started 0.7-0.9 Hz off with a "certified"
   prior. Verified frames now ingest unclamped (`streaming_ofdm_decode.cpp`, control-first path).
3. *OFDM time-domain pre-correction (65-tap full-band Hilbert).* Quadrature gain is accurate only
   above ~2.2 kHz, so every carrier below keeps an image of (1−G)/(1+G) (−1.7 dB at 140 Hz, −11 dB
   at 1 kHz) that the rotation moves to f + 2·CFO, plus a 32-sample delay and a 32-sample start-up
   transient. The demod's complex NCO (`toBaseband`) applies CFO exactly, so the pre-correction is
   now OFF by default (`ULTRA_CFO_PRECORRECT=1` restores it for a rig A/B). Harness, Good@20 QPSK
   R2/3 at a forced-true 7.3 Hz: 13.5 % with it, **4.2 % without = the 0 Hz baseline**.
4. *Chirp guard fell back to an UNESTABLISHED 0 Hz.* `limitConnectedCFODrift` replaced any chirp
   with correlation < 0.85 by the tracker's value — on a fresh tracker the default 0 Hz, which the
   0 Hz simulator made look like the truth. 27/48 Good@20 frames were forced to 0 at a 7.3 Hz
   offset (outside the LTS stage's 5 Hz window). `CFOTracker::established()` (a value MEASURED
   since the last reset) now gates the guard; an unestablished tracker accepts the chirp and the
   first OFDM frame's LTS corrects any phantom. Tests: `StreamingSignalPolicy` (the old
   "phantom rejected to tracked 0" case encoded the simulator assumption and is replaced).
5. *Chirp search window cut off the up-chirp peak.* With a positive CFO the up-chirp's correlation
   peak PRECEDES the chirp start by κ·CFO samples (κ = 10 samples/Hz); a chirp starting exactly at
   the post-frame search floor (every FULL-anchored resend group, right after its descriptor) was
   never found (corr 0.08) ⇒ mistimed light-LTS fallback (−427 samples), group lost, resend
   repeated (3× in a row, Good@20 at +7.3 Hz; never at −23.5 Hz, where the peak lands later).
   Chirp searches may now start `kChirpCfoPeakLeadSamples` = κ × 100 Hz = 1000 samples before the
   floor; the LTS-type full-anchor fallback still skips that lead (the floor's original job).
6. *MC-DPSK CFO.* A 127-tap Hilbert pre-shift with an UNCOMPENSATED 63-sample group delay (every
   symbol window slid 63 samples: training SNR read 6.4 dB on a 12.1 dB link ⇒ the connect-time
   SNR pushed AWGN@12 onto MC-DPSK), and it ZEROED the CFO after use ⇒ data-only burst
   continuations were demodulated with no correction at all (every 8-CW continuation lost at
   +7.3 Hz). The CFO is now removed inside the per-carrier correlator (`demodulateOneSymbol`:
   carrier term restarting per symbol as the modulator does, CFO term continuous across the
   frame and every continuation). Exposed by the better baseline: the residual jitter tracker's
   heuristic no-harm gates miss cycle slips (5 Hz-peak jitter at 3 Hz), so the demod now also
   keeps the UNTRACKED soft bits and `decodeFrame` decodes them when the tracked frame fails
   (LDPC as the arbiter); `MCDPSKClockOffset` 5 Hz @ 3 Hz: FAIL/FAIL → PASS/PASS.

**Evidence — harness** (`measure_ack_fer`, production geometry, seeds 7+11, 96 frames per cell,
FER, old → fixed): Good@20 QPSK R2/3 at +7.3 / −23.5 Hz 62.5 % / 56.2 % → **5.2 % / 5.2 %**
(0 Hz: 5.2 %); Good@20 16QAM R2/3 79.2 % / 74.0 % → 31.2 % / 30.2 % (0 Hz: 28.1 %); Moderate@20
QPSK R1/2 47.9 % / 42.7 % → **1.0 % / 1.0 %** (0 Hz: 1.0 %); AWGN@12 QPSK R1/2 2.1 % / 1.0 % → 0 / 0.
The PHY is now CFO-invariant to within one frame per 96. At exactly 0 Hz three cells cost one
frame/96: the old fallback-to-0 was "right" only because the simulator's truth was 0.

**Evidence — GUI gate** (OTASim, 21 KB, bps; 0 Hz / +7.3 Hz BEFORE today's fixes / +7.3 Hz
fixed). Good@20 QPSK R2/3 pinned s42: 1740 / 890 / **1700**; Good@20 adaptive s42: 1620 / 1160 /
**1720**; AWGN@12 QPSK R1/2 s42: 1340 / **FAIL** (connect SNR read 7.2 dB ⇒ MC-DPSK, which then
decoded nothing) / **1330** (OFDM negotiated); the same in structure mode: 1460 / FAIL / **1510**;
structure-mode Good@20 adaptive s42: 1950 / 1550 / **1940**; Moderate@20 R1/2 s43: 1340 / 1290 /
1270; Good@20 adaptive s43 at −23.5 Hz: 1730 → 1720. All PASS, CRC-clean, 0 RTOs in the fixed
round. 0 Hz sentinel (Good@20 adaptive s42) = 1620, the pre-change value. With the LTS-gate fix
alone (0 Hz, rung pinned): Moderate@20 R1/2 1140 → 1340 (s42, s43; the session's first group no
longer lost), adaptive Moderate@20 s43 ~1360 → 1640, structure-mode Moderate s43 1100 → 1480.

**Files.** `src/ofdm/lts_cfo_update.hpp` (new), `channel_equalizer_lts.cpp`, `demodulator_impl.hpp`,
`ofdm_stream_processor.cpp`, `include/ultra/ofdm.hpp`; `src/waveform/waveform_interface.hpp`,
`ofdm_chirp_waveform.{hpp,cpp}`, `mc_dpsk_waveform.{hpp,cpp}`; `src/psk/multi_carrier_dpsk.hpp`;
`src/sync/cfo_tracker.{hpp,cpp}`, `signal_policy.hpp`, `sync_controller.{hpp,cpp}`;
`src/gui/modem/frame_demodulator.cpp`, `streaming_ofdm_decode.cpp`,
`streaming_sync_acquisition.cpp`; `src/ota_channel_core/models.{hpp,cpp}`,
`session_config.hpp`, `session_context.cpp`; `tools/ota_simulator.cpp`, `gui_qso_scenario.sh`,
`measure_ack_fer.cpp`; tests `test_lts_cfo_update.cpp` (new, CTest `LtsCfoUpdate`),
`test_channel_core_models.cpp`, `test_streaming_signal_policy.cpp`. ctest 106/106.

---

## 2026-11-08 — FEAT: preamble-less burst acquisition — `ULTRA_BURST_ACQ=structure` (knob, default `chirp`)

**What / why.** Stage 2 of the 2026-11-08 speed plan. In connected wideband OFDM every data
group opened with a ~1.2 s dual chirp (≈13 % of a QPSK burst cycle) whose only connected-mode job
is to tell the receiver where the group starts. The receiver can find that start from the frame's
own known structure instead: the burst descriptor is always the same control-profile light frame
(LTS pair + 7 data symbols with known scattered pilots).

**Receiver (`OFDMChirpWaveform::detectFrameStructure`).** Unit lagged products of KNOWN cells —
an LTS (Zadoff-Chu) cell → a data-pilot cell of a non-zero pattern on the same carrier —
de-rotated by the known product q, which is pseudo-random across carriers (so CW tones and other
stationary signals, which are coherent across bins, are scattered: tone-immune by construction;
LTS1→LTS2 and pilot→pilot pairs have q = 1 and are excluded for that reason). Summed coherently
per lag group: χ = Σ_L |S_L|²/n_L ~ Gamma(K,1) on noise; channel gain/phase, a timing offset
inside the CP and a constant CFO cancel or become one phase per lag. Both burst-marker hypotheses
are tested (group heads carry LTS1 negated). Threshold = Gamma⁻¹ at the per-pass false-lock budget
(1 per hour of continuous searching at one pass per `CORRELATION_STEP`), split by the union bound
over candidates × templates × 2 hypotheses — a probability law, no tuned constant. Templates:
control profile (descriptor) + current data geometry. Timing: earliest crossing → local maximum →
LTS phase-ramp fine timing; the reported start puts the FFT window in the middle of the CP's
ISI-free region.

**Integration.** Only the connected GROUP-START search runs it (`searchForSync`, the search that
waits for the dual chirp in chirp mode), on a window of template span + search backtrack + RMS
probe = 21 800 samples (`SyncController::structureSearchWindowSamples`; every frame is wholly
inside the first two windows that see it) instead of 120 000. In-group frames keep the warm
light-LTS lock (`detectDataSync` untouched). The handshake-confirmation window keeps the chirp
search (the half-open MC-DPSK CONNECT fallback needs a dual-chirp lock); the half-duplex
ACK-listen suppression is honoured. A structure lock takes the expected-full-anchor contract
(backstop, LLR-hold immunity); readiness waits for the full member frame when a structure lock is
an unmarked member of an in-flight group, so the HEADNULL late-join can run. Sender: warm
descriptors go chirp-less (K → ∞, clean streak 1), ACK-revealed repairs and descriptor-committed
switches no longer force a chirp; the session-first burst and RTO resends keep it. A chirp-less
burst start gets a SETTLING lead-in fill: the first 30 ms of the 150 ms lead-in stay silent (T/R
relay, `kTxRelaySilentFloorMs`), the rest carries random-data OFDM symbols at the data profile
with a 5 ms raised-cosine ramp, so a real radio's ALC and the peer's AGC settle before the first
LTS (the chirp's other job). Airtime unchanged. Default path byte-identical (sentinel below).

**Bring-up bugs (new code only, never on a default path).**
1. *Stall at 6 % resending* (operator-observed): the first build hooked the detector into
   `detectDataSync` for EVERY light search; its 11 200-sample template never fits the 4 416-sample
   warm window or the 9 600-sample light window, so no data frame was ever acquired → RTO loop.
   Fixed by the single `searchForSync` dispatch (INV-SYNC-STRUCT-001) + regression test.
2. *Post-switch RTO loop / rate churn* (operator: "a lot of mode changes"): one coherent sum mixed
   LTS1- and LTS2-referenced pairs and CANCELLED on marked group heads, so after every rate switch
   the head was missed, frame 2 locked as a "group start" and every member was dropped as
   HEADNULL → RTO → rate demote → re-climb (×6 per run). Fixed by the two-hypothesis statistic
   (INV-SYNC-STRUCT-002) + regression test. The default controller is calm (1 switch per 21 KB on
   Good@20 in 5/5 earlier runs).
3. *HEADNULL drops after a missed head* (Moderate@20, 4 drops): a structure lock lands ~0.45 s
   into a 1.24 s member, the late-join requires the whole member in the ring and gave up. Fixed in
   readiness (see Integration).

**Evidence (`tools/gui_qso_scenario.sh`, OTASim, 21 KB, rung PINNED with `ULTRA_FORCE_DATA_MOD/
RATE` + `ULTRA_LOCK_RATE=1` + `ULTRA_RX_RATE_AUTHORITY=0` so rate churn cannot confound the A/B;
goodput bps, chirp → structure).** Good@20 QPSK R2/3: s42 1740 → 1980 (+13.8 %), s43 1530 → 2060
(+34.6 %), s44 1480 → 2060 (+39.2 %). QPSK R1/2: AWGN@12 s42 1340 → 1460 (+9.0 %); Good@15 s42
1250 → 1240 (tie: one tone ACK lost on the reverse link cost an RTO in the structure arm — that
path is identical in both modes), s43 1140 → 1220 (+7.0 %); Moderate@20 s42 1140 → 1220 (+7.0 %,
after fix 3; 1260 with 4 HEADNULL drops before it), s43 1140 → 1100 (−3.5 %: the session's first
group — chirp-acquired in BOTH arms — read a 2.7 Hz chirp CFO on fading (true 0) and the LTS
residual correction was blocked by the pre-existing seed gate, CHANGELOG 2026-07-29; it survived in
one fade realization and not the other). 8 pairs: mean +13.3 %, 6 wins / 2 losses, both losses
explained by mechanisms independent of the acquisition mode. Adaptive (default
controller) Good@20: s42 1620 → 1950, s43 1480 → 1980. All PASS, both CRCs; structure arms 9-15
chirp-less descriptors per transfer, 0 RTO except the lost ACK. Default-path sentinel Good@20 s42
= 1620 bps, identical to the pre-change build. Unit: `FrameStructureDetector` (detection/timing
0-20 dB, 0/60 noise false alarms, CW-tone immunity, ±3 Hz unknown CFO, marked heads, warm-window
`detectDataSync` regression, settling fill never triggers) + 18 related suites green.

**Not validated / why default stays `chirp`.** Real radio: ALC/AGC with no chirp (the settling
fill is the mitigation; the sim has no ALC/AGC model), CFO drift with no chirp re-estimate (the
tracked CFO + LTS residual stage carry it; the GUI sim has no per-station CFO/ppm yet — plan
Stage 0.3), n = 1-3 seeds per cell. Rig A/B recipe: set `ULTRA_BURST_ACQ=structure` on BOTH
stations. Demolition of the chirp-skip workarounds after the rig: REMOVAL_BACKLOG R15.

**Files.** `src/sync/acquisition_mode.hpp` (new); `src/waveform/waveform_interface.hpp`,
`ofdm_chirp_waveform.{hpp,cpp}` (`detectFrameStructure`, `frameStructureSpanSamples`,
`generateSettlingSymbols`); `src/sync/sync_controller.{hpp,cpp}` (`detectStructureAnchor`,
window constants — byte-identical refactor); `src/gui/modem/streaming_sync_acquisition.cpp`
(dispatch, readiness); `streaming_decoder.{hpp,cpp}`; `streaming_encoder.{hpp,cpp}`
(chirp-less schedule, settling fill); `modem_engine.{hpp,cpp}` (`postProcessTx` fill);
`src/protocol/connection.cpp` (anchor reasons), `connection_policy.hpp`
(`kTxRelaySilentFloorMs`); `tests/test_frame_structure_detector.cpp` (new, CTest
`FrameStructureDetector`). Docs: INVARIANTS (INV-SYNC-STRUCT-001..005), CFO_CORRECTION_FLOW,
MODEM_INFRASTRUCTURE_MAP, REMOVAL_BACKLOG R15.

---

## 2026-11-08 — FEAT: measured-noise LLRs (default ON) + one-codeword-per-frame turbo FEC (knob, default LDPC)

Stages 0-1 of the 2026-11-08 speed plan.

### What was broken

**1. LLRs saturated at high SNR (all coherent rungs, worst on 8PSK/16QAM).** The LLR noise
variance came from THERMAL noise (+ modelled estimate error). The real post-equalization error
also holds channel-estimate interpolation/staleness error, residual CFO/timing phase and EVM.
The decoder is NORMALIZED MIN-SUM, invariant to a uniform LLR scale EXCEPT through the MAX_LLR
= 20 clip — so when the model under-reads the error, every LLR clips and the frame decodes as
hard decisions. Signature: FER RISING with SNR (8PSK R3/4 on ITU Good, legacy geometry: 29 %
@24 dB → 40 % @40-60 dB).

**2. The FER harness misreported every historical number.** (a) The first frame of every
`measure_ack_fer` run failed (constant 1/run): on a fresh decoder the anchor wait arms inside the
first 100 ms chunk, moving the search floor past the chirp at sample 0. (b) All historical FER
used 4-CW frames and LONG CP; production is cw8/12/16 with MEDIUM CP. (c) `--mod dqpsk|d8psk`
silently measured coherent QPSK. Logged as BUG-HARNESS-003.

### What changed

- **`src/ofdm/measured_llr_noise.hpp` + end of `equalize()` (`channel_equalizer_equalize.cpp`):**
  received-domain decision residual r = Y − H·x̂ → running per-pass mean s2 → floor
  s2/(|H|²+σ²) (same MMSE form as the model with thermal σ² replaced by the total) → expected
  variance v = max(model, floor) (both are lower bounds). A Gaussian-scale-mixture (Student-t)
  per-cell blend ((α−1)v + e_c)/(α+1), with tail weight α = 2(R−1)/(R−2) from the STANDARDIZED
  residual moment ratio R, acted on only when R − 2 exceeds 3 standard errors (2/√n under the
  Gaussian null, delta method). Never below the model. Runs LAST, so DD-tracker gates, the EVM
  meter and the ZF stage are untouched. Knob `ULTRA_LLR_MEASURED_NV` (default ON, `=0` off).
  Per-frame resets at all four frame-start sites (`ofdm_stream_processor.cpp`).
- **Turbo FEC (`src/fec/turbo_codec.{hpp,cpp}`, `src/fec/crc32c.hpp`):** ONE codeword per OFDM
  data frame. PCCC of two 8-state RSC (13/15 octal), each terminated; deterministic S-random
  interleaver (integer-only SplitMix64 — std::shuffle differs between libc++ and libstdc++);
  exact rate matching to the frame's air bits (Bresenham parity selection, systematic repetition
  at low rate) folded with a frame-wide random channel permutation; info = whitened payload +
  CRC-32C (drives early stop); scaled max-log-MAP, 16 iterations, extrinsic 0.75. Table digests
  pinned in `TurboCodec`. Frame wrapper `encodeTurboFixedFrame`/`decodeTurboFixedFrame`
  (`frame_v2.cpp`) keeps the air geometry (cw × 648 bits), payload capacity and the
  `CodewordStatus` vector shape. TX dispatch at the fixed-frame site in `streaming_encoder.cpp`;
  RX dispatch in the `decodeFixed` lambda (`streaming_ofdm_decode.cpp`). OFDM data frames only;
  control/descriptor/ACK/DATA_REPAIR/MC-DPSK CONNECT stay LDPC. Lockstep knob
  `ULTRA_DATA_FEC=ldpc|turbo` (default `ldpc`).
- **Turbo HARQ:** whole-frame chase combining, fresh decode first, keyed by the decoded header or
  a failed decode's HCRC-verified header; `SoftCombineBuffer::Key::header_crc` (0 for LDPC keys,
  so LDPC is unchanged) separates any header change; same-reception guard (a key retained < 3 s
  ago is the timing-retry of the same reception — never self-combined).
- **FEC-independent frame evidence:** LTS-pair χ = |Σ unit(H1·H0*)|²/N (~Exp(1) on noise / a
  misaligned window) via `getLastLTSPairChi()`; a failed turbo frame with χ ≥ ln(10³) sets
  `DecodeResult::frame_evidence`, which exempts it from the 0/N-codewords forced chirp re-anchor
  (a turbo frame is all-or-nothing, so without this every fade would read as a sync loss). The
  constituent-extrinsic agreement statistic was measured first and REJECTED (failed real frames
  0.48-0.73 overlap noise 0.47-0.54).
- **Harness (`tools/measure_ack_fer.cpp`):** `--geometry production`, `--preroll-ms N`,
  `--fixed-budget 1`; default `--mod qpsk`. Shared `padFixedFrameInfo()` (LDPC byte-identical).
- **Docs:** KNOWN_BUGS (BUG-COHERENT-MODERATE-DOPPLER-FLOOR, BUG-HARNESS-003); MODEM_INFRASTRUCTURE_MAP
  (new rows + four stale rows corrected against the code: anchor-skip K default 1, descriptor mode
  switch ON, SoftCombineBuffer ON in production, production CP MEDIUM); REMOVAL_BACKLOG R14.

### Test verification

- New CTests `MeasuredLlrNoise`, `TurboCodec`, `TurboDataFrame` (codec invariants, pinned digests,
  round trips at every production geometry, AWGN bounds, 20 % erasure, CRC traps, chase combining
  12/12 both-failed pairs recovered).
- LLR model, `measure_ack_fer --geometry production --preroll-ms 300`, 6 seeds × 24 frames (144 per
  cell), off → on: 8PSK R3/4 Good @20 20.8 → 16.0 %, @30 4.2 → 0.7 %; 8PSK R2/3 Moderate @20
  48.6 → 42.4 %, @26 36.8 → 32.6 %; 16QAM R2/3 Good @24 7.6 → 5.6 %; QPSK, AWGN low-SNR and ACK
  frames neutral — no cell worse.
- Turbo vs LDPC (8-iteration build, paired channel samples, 96 frames/cell), SNR at FER 10 %:
  AWGN QPSK R1/2 +0.88 dB, R2/3 +0.45, 8PSK R2/3 +0.69, 16QAM R2/3 +0.55, QPSK R1/4 > 1 dB;
  Good QPSK R1/2 +1.02, R2/3 +0.54, 8PSK R2/3 +1.56; R3/4 better through the waterfall and within
  noise in the tail. Moderate: 8PSK R2/3 43.8 → 34.4 % @20; the QPSK Doppler floor is untouched
  (not an FEC problem). 16 iterations / scale 0.75 measured further 3-4× FER reduction at the
  waterfall (codec-level BPSK).
- GUI gate (`tools/gui_qso_scenario.sh`, two real `ultra_gui -sim` over OTASim, 21 KB), LLR model
  off / on, all PASS CRC-clean: Good@20 adaptive (lands on QPSK R2/3) s42 1620/1620, s43
  1480/1480, s44 1700/1700, s45 1710/1430 bps; Moderate@20 s42 1510/1510, s43 1380/1350;
  forced 8PSK R2/3 Good@24 s42 2350/2540, s43 2370/2270 (mean +1.9 %, n=2 — inconclusive).
  The gate is deterministic per seed: bit-identical pairs mean the model changes no QPSK
  decision at these SNRs; its value is on the higher rungs Stage 4 re-anchoring will open.
- Targeted CTest subset (35 suites: OFDM, FrameV2, SoftCombine, interleavers, LDPC, streaming
  decode/encode policies, connection, ARQ, SNR/EVM calibration, turbo): 35/35 pass.
