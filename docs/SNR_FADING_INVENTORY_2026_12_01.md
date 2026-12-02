# SNR and fading estimators: inventory, measured accuracy, unification plan (2026-12-01)

Every SNR and fading-index estimator in the modem, what it measures, who consumes it, and what the
2026-12-01 night changed or measured. Line numbers drift; the function names are the anchor.

## 1. One convention (INV-INBAND-001)

In-band power = power through the reference 101-tap 50-2950 Hz Blackman FIR (`FIRFilter::bandpass`,
the simulator's dial filter). Its noise bandwidth `inBandNoiseBandwidthHz()` = sum h^2 x fs/2 =
**2606.1 Hz**. Until 2026-12-01 three conventions coexisted: FIR powers, an analytic "2900 Hz" (MC-DPSK
data-aided, 16-FSK, margin test, burst-tail tests: 0.46 dB low) and OFDM per-carrier -> broadband ->
in-band (correct). The EVM SNR (OFDM rate selector) is a fourth domain on purpose: per-carrier
post-equalizer Es/N0, compared with per-rung decode thresholds.

## 2. SNR estimators

| # | Estimator | Where | Noise reference | Averaging | Published as |
|---|---|---|---|---|---|
| E1 | MC-DPSK training fit | `updateTrainingSNREstimate` | fit residual over the 8 training symbols | ratio of means, one fade state | MCDPSK_IN_BAND when the frame failed |
| E2 | MC-DPSK data-aided (DPSK) | `updateDataAidedSNREstimate` | phase chord error vs decisions (bounded per cell) | **mean of 0.2 s block ratios** | MCDPSK_IN_BAND (decoded frames) -> ConnectSnrPool |
| E3 | 16-FSK reading | `demodulateMfskSoft` | per-symbol median of non-max tones (2026-12-01; frame median before) | noise-effective (capacity-equivalent) | same field, less `kMfskOverDbpskReadingDb` 6.5 |
| E4/E5 | MC-DPSK physical (training / data span) | `updateTrainingSNREstimate`, `updateDataSpanPhysicalSNR` | inter-chirp gap (center 60 %, one ~60 ms snapshot), max with idle floor | power ratio, presence gate 0 dB | physical ring, pool `physical_db` |
| E7 | chirp physical sample | `streaming_sync_acquisition.cpp` | raw gap | chirp power / lift | physical ring only |
| E8 | idle in-band | `IdleNoiseSNREstimator` | min of 15 x 200 ms windows / dB EMA | - | IDLE_IN_BAND, display |
| E9 | OFDM LTS broadband | `channel_equalizer_lts.cpp` | max(guard-bin var, LTS difference) | per frame | OFDM_BROADBAND, ring, display |
| E13 | OFDM DD-EVM | `channel_equalizer_equalize.cpp` | decision-directed residual | per frame | EVM rate selector |
| E14 | chirp correlation proxy | `chirpSyncQualityDb` | - | - | SYNC_QUALITY (rejected by rate consumers) |
| E15 | MC-DPSK noise bins (new) | `noiseBinFadingAndSnr` | **the bins between the carriers, every symbol** | noise-effective + ratio of means (diagnostic) | logged; drives fading index and LLRs |

Dead or diagnostic only: the 1-LTS fallback (fabricates 15 dB, unreachable), the pilot-residual SNR
(gated off), `ChannelQuality`, `SyncResult.snr_estimate`, `isFading` x4, several unread rings
(`rx_auth_gamma_ring_`, pooled group EVM, `burst_obs_*`) - REMOVAL_BACKLOG candidates.

## 3. Fading indices

| # | Index | Definition | Consumers |
|---|---|---|---|
| F1 | MC-DPSK (DPSK) | freq CV of mean \|x\| (no noise correction, includes the passband shape) + temporal: power variance less what the noise explains, its mean AND its swing (noise bins, 2026-12-01) | connect pick class (pre-connection only) |
| F2 | 16-FSK | same with per-symbol tone noise (2026-12-01) | handshake override |
| F3 | OFDM LTS | across-carrier CV of \|H\| less 0.25/(SNR M) | class (pool), staircase column, CW pick, **and the OFDM demodulator's DD gating / LLR fading scaling** |
| F6 | Doppler coherence | temporal decorrelation of LTS \|H\|^2, after 24 readings | Good/Moderate refinement |

Classes: AWGN < 0.15 <= Good < 0.76 <= Moderate < 1.10 <= Poor. F3 reads AWGN as Good at 8 dB
(0.17-0.26) and cannot separate Good/Moderate/Poor (0.36-0.39 on the GUI): BUG-OFDM-FADING-INDEX-READS-AWGN-AS-GOOD.

## 4. Conversions that exist to compensate another estimator

`kMfskOverDbpskReadingDb` (6.5), `kMcDpskReadingBelowChannelDb` (5.4), `mcDpskDbpskDataOverControlReadingDb`
(~2.94), the TX PAPR offset (prior -2.9 with peak control), the affine fading basis
(clamp(19.55 - reading, +2, +11), fitted on 48 connects at ONE dial of 20 dB - between readings 8.5 and
17.5 it outputs 19.55 whatever the channel), the flat +5 basis, the Moderate saturation bound, the physical
cap (+2 over a ring that mixes three scales), `kOfdmLegacyAnchorScaleOffsetDb` 8.70 (now only a `< 0`
"not fed" sentinel). The data-aided +0.5 dB "residual calibration" was the 2900/2606 Hz gap and is gone.

## 5. Measured accuracy at the CONNECT (GUI gate, hardware TX, truth = dial - 5.45 dB)

| Channel | Truth | Noise bins (ratio of means) | Routed data-aided (E2) |
|---|---|---|---|
| AWGN 0 | -5.45 | -5.6 | -5.3 |
| Moderate 20 | 14.55 | 13.8 | 11.4 (basis lifts it to ~17) |
| 80m QRN 0 | -5.45 | -6.3 | -2.8 |
| 80m QRN 8 | 2.55 | 2.1 | 6.5 |
| 40m power line 0 | -5.45 | -4.6 | -3.1 |

The noise-referenced reading is accurate on every noise; E2 is 2.4-4 dB high on real noise and fade-low on
fading, and the basis/cap stack exists to patch it.

## 6. Unification plan (what is left)

1. **Route the noise-referenced reading** (E15, noise-effective) as the MC-DPSK reading and **delete** the
   fading basis, the saturation bound and the physical cap at entry (`dialEquivalentSnrDb`,
   `connectAffineCorrectionDb`, `boundByPhysicalEvidenceDb`, `physical_channel_*` plumbing) - one change with
   the floors re-measured on its scale. A prototype A/B (2026-12-01, old floors) read every channel
   honestly but lost at Good 5-12 dB because the floors sat on the inflated scale; the floors were re-measured
   the same night (0.5 / 2.0 judged), so redo that A/B on them before deleting.
2. **One physical reference**: the noise bins for DPSK frames, the tones for 16-FSK, the LTS for OFDM; drop
   the gap snapshot (E4/E5/E7) and the mixed-scale ring (BUG-PHYSICAL-SNR-RING-MIXED-SCALES).
3. **PEP-referenced channel scale**: express every reading as PEP over in-band noise (+ the transmitted
   waveform's measured crest, from a CTest on the real encoder + peak control), so 6.5 / 5.4 / 2.94 / the
   PAPR prior become one measured crest table.
4. **OFDM fading = variation in time** (not across carriers): exact Rician noise moments, the static response
   removed, and the DD / LLR gates re-validated with it (they read this index).
5. **Decode-predictive decisions under impulsive noise**: the noise-effective SNR is the principled bridge
   (equal to the mean on steady noise, credits the quiet between crashes); the PING classifier needs the
   same idea (BUG-PING-CLASSIFIER-CRASH).
