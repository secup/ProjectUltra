# Shared quantities map: one computation per quantity

Input to docs/ARCHITECTURE_PLAN.md §2 item 6 ("one quantity, several computations"): the shared foundations every layer would read.

- **Source:** `.claude/worktrees/land-d` at `68bc2147`, read only. Nothing was built or run.
- **Paths:** relative to that root.
- **How each file:line was checked:** read with `grep -n` / `sed -n` during this pass. A sample from every section was re-checked against the source while merging.
- **Not measured:** no throughput, FER or timing number here was measured. Timing numbers are computed by hand from the constants in the code.
- **Counts:** the plan's counts were claims, and every one was low. The real counts are in the table below.

## Summary

| # | Quantity | Plan claim | Found | Worst disagreement | Proposed home |
|---|---|---|---|---|---|
| 1 | SNR scales | ~10 | 15 receive estimators + 1 TX-level estimator; 17 conversion or offset constants; 12 sites that hold or compare readings on mixed scales | One "physical SNR" ring of 8 readings mixes three references (`streaming_decoder.hpp:625-658`). The chirp-span sample reads 3.0 dB above the training-span sample of the same frame (`streaming_sync_acquisition.cpp:1257`), and OFDM meter readings join the same ring. The connect pick is capped by this ring (`connection_handlers.cpp:491-494`); the follow caps the same formula with MC-DPSK readings only (`connection_follow.cpp:273`). | `src/measure/snr_scale`: one reading type `{dB, reference, basis, estimator, sample position}`, the geometric conversions, and one TX level model shared by GUI and TNC |
| 2 | Noise floor | 3 | 3 receiver-floor estimators (confirmed), plus a second carrier-sense instance in the monitor, 15 per-frame noise estimators, and the simulator's own definition | One absolute floor, three ways: <br>• idle meter: 50-2950 Hz FIR, min of 200 ms means <br>• inter-chirp gap: one mean over ~60 ms <br>• carrier sense: 200-2900 Hz bins, 30th percentile over 4.1 s <br>In the same frame the gap is used as max(gap, idle floor) for the physical SNR but raw for the chirp-span sample and the presence tests. | `src/measure/noise_floor`: one floor object per receive chain (per-bin floor, in-band total, gap measurement, one max(gap, floor) rule) |
| 3 | CFO | 7 copies | 9 estimators (2 discarded or unreachable); 18 stores; 8 tracker/policy sites; 5 bound families. 11 places hold the session CFO. 2 `CFOTracker`s per engine diverge after connect. No sign or units mismatch. | Two formulas for the chirp phantom bound: 2 ms delay × chirp rate / 2 (`signal_policy.hpp:51-61`) and CP / (2 kappa) (`lts_cfo_update.hpp:136-166`). Both give 4.8 Hz wideband; on 500 Hz they give 1.0 vs 2.0 Hz. The tone ACK uses the wideband 4.8 Hz bound and ±100 Hz range in every band. | `src/sync/link_cfo.hpp`: one `LinkCfo` per receiver × sender, owning the derived bounds, one LTS-pair reading, and all CFO state |
| 4 | In-band 50-2950 Hz filter | 10+ | 27 sites in the 50-2950 family (7 decoder and 4 PSK builders type `50, 2950, 101` inline); 12 sites on other bands or a nominal bandwidth; 5 band-plan rows (chirp 300-2700 typed in 5 production places) | Two implementations of one FIR (`dsp/filters.cpp:61-79`, `sim/tx_burst_normalization.cpp:59-79`). The 9.642 dB broadband-to-in-band offset is typed in at `ota_channel_core/models.hpp:26`, and the OFDM SNR reads it from that simulator header (`channel_equalizer_lts.cpp:130-131`). `peak_control.cpp:71` uses 3000 Hz instead of B = 2606 Hz (+0.61 dB). Carrier sense at 200-2900 Hz misses 3 of the 59 wideband carriers. | `src/dsp/in_band.hpp` (one FIR, its noise bandwidth B, the broadband/in-band offset) + `src/dsp/band_plan.hpp` (chirp, occupied, tone-ACK, carrier-sense bands, derived from the waveform configs) |
| 5 | Timing formulas | 4 | 72 sites: 5 frame-airtime models, 4 ACK-timeout formulas, ~25 derived deadlines, 7 copies in frontends, OTASim and tools | One wideband QPSK R1/2 5-frame burst is modelled as 7560 ms (`wideOFDMBurstAirtimeMs`) and 7794 ms (`physicalDataRoundTiming`), but sent as 6594 ms: both models price a 1.2 s chirp a warm burst never sends. `computeWideOFDMAckTimeoutMs` (`connection_policy_arq.hpp:331-357`) gives 24.4 s while the resend fires at 17.6 s; the 24.4 s still drives link loss, follow timing and the monitor. The tone ACK (0.41-6.8 s) is priced 5 different ways, never as itself; `kLongestAckMs` = 3.4 s (`connection_arq.cpp:713`) but the longest rung is 6.8 s. | `src/phy/airtime.hpp` (sample counts from the encoder's own configs, pinned to encoder output by a CTest) + `src/protocol/round_timing.hpp` (one half-duplex round model) |
| 6 | Rung tables | — | 63 sites: 26 define a rung property, 37 restate one | MC-DPSK 16-FSK codewords per frame: 3 in `ladderRungForId` (`connection_policy_selection.hpp:65-66`) vs 4 in `recommendCWCount` (`connection_policy_timing.hpp:324-346`, via the R1/4 rate descriptor); `monitor_station.cpp:199-201` and `:416` use one each. The SNR each rung needs sits in 6 tables on 5 scales, which rank the rungs differently. A6 (all three defects) verified. | `src/protocol/rung.hpp`: one record per rung; `rung::Id` = the 4-bit session rung word |
| 7 | Fading / channel class | 2 | 5 fading-index estimators, 3 Doppler estimators, 8 classifiers or class mappings, 4 aggregators, 2 wire quantizations | One 0.13 AWGN/fading threshold (`waveform_selection.hpp:98`) classes three different statistics: OFDM index (noise-free, blind to flat fading), DPSK index (raw amplitude CV), 16-FSK index (noise-corrected power CV). `ConnectSnrPool` averages them together. Three Doppler models in one receiver; the retransmit pacing feeds a Gaussian sigma into Clarke's max-Doppler formula (~2x, by reading). | `src/channel/channel_state.hpp`: one `ChannelState` per path, one design-channel table, one Doppler model, a `Class` enum |
| 8 | Wire layouts | 10+ files | 19 live layouts + 5 dead that still compile; 37 files (19 define, 18 hand-code offsets, masks or CRC spans); 648 bits defined 10 times; **no version field** (confirmed) | The codeword count is packed as `cw & 0x0F` (`frame_v2.hpp:75`), so 16 (the default for wideband 16/32/64QAM) goes out as 0 = "absent" and is restored only because the receiver's default is also 16 (`connection_handlers.cpp:884-886`). The same count has 3 other encodings. The MC-DPSK and OFDM compact DATA frames solve one problem two ways. | `src/wire/`: a constexpr field table per layout, typed pack/parse, one codec per shared sub-field, and `kWireVersion` folded into the CRC seeds |
| 9 | Clocks | 3 | 5 time sources, including 4 separate receive-sample counters. Wall-clock decision reads: decoder 11, engine/StationCore 10, GUI 26, TNC 9. Connection: 11 reads, as claimed (5 are decisions, plus 2 indirect via callbacks). | One DATA round runs on three clocks: play-head delay on wall time (`connection_rate.cpp:1291`), the RTO on tick elapsed, and the tone-ACK window on the monitor's own sample counter (`tone_burst_ack_monitor.cpp:44`). The GUI drops ticks ≥ 1000 ms (`app.cpp:2247`); the TNC clamps them to [1, 1000] (`ultra_tnc.cpp:1310`). | `src/core/station_clock.hpp`: a receive-sample time base written only by the RX feed, with TX air end and PTT tail on the same scale |

## Facts that appear in more than one section

Each of these has one row per section below; whichever home is built first should own it.

- **Codeword count 16 → 0 on the wire:** Q6 (where cw is defined) and Q8 (`frame_v2.hpp:75`). `ULTRA_MAX_OFDM_RATE` can also produce off-ladder rungs (Q6).
- **9.642 dB broadband/in-band offset:** Q1 (an SNR scale conversion) and Q4 (where B lives).
- **PTT tail:** 50 ms on SDL ticks in the GUI, 200 ms on tick elapsed in the TNC, 50 ms in OTASim, and 0 announced by the protocol (Q5, Q9).
- **TX level offsets** (5.4 / 6.5 / 2.94 / 1.0 dB): Q1. The PAPR model behind them lives in `peak_control.cpp`, which Q4 also flags for its 3000 Hz bandwidth.
- **Tone-ACK band and CFO bounds** (wideband 4.8 Hz and ±100 Hz used in every band): Q3 (CFO) and Q4 (band plan).
- **Fading byte:** quantized with a 0.2 step on the tone CONNECT_ACK and 0.01 on frames (Q7, Q8).
- **Rung word low/high split:** documented both ways (`tone_burst_constants.hpp:361` vs `tone_burst_payload.hpp:38`) and split or joined by hand at 8 sites (Q6, Q8).

## Recommended build order

Ordered by what each home needs, and by how many others it unblocks.

1. **Q4 in-band filter + band plan.** Needs nothing. Unblocks Q1, Q2, carrier sense, and the tone-ACK band (Q8). Also removes the PHY's dependency on a simulator header.
2. **Q9 station clock.** Needs nothing but a continuous RX feed. Unblocks:
   - Q2 (carrier sense reads `steady_clock`);
   - Q3 and Q7 (time bases, CFO step aging);
   - Q5's deadline side;
   - faster-than-real-time replay (plan §2 item 3).

   Open question, answered 2026-12-10 (B1): every receive chain is fed continuously while its station is keyed.
   OTASim feeds the half-duplex blanking as zeros at the sample clock, the TNC blanks with zeros
   (`receiveBlankedWhileKeyed`), and the GUI radio path does too since INV-RX-KEYED-001. So the receive-sample count
   is a continuous time base.
3. **Q2 noise floor.** Needs Q4 and Q9.
4. **Q1 SNR reading type and TX level model.** Needs Q2 and Q4. The fading basis comes from Q7, but the reading type can carry it as a field until then.
5. **Q7 channel state.** Needs Q9 and Q2. Feeds Q1's selection basis and Q6's anchor columns.
6. **Q6 rung record.** Its thresholds need Q1's scale tags. It feeds Q5 (codeword counts, windows) and Q8 (rung word, codeword count).
7. **Q8 wire module.** Needs Q6, Q1 and Q7 for what the fields mean; the field tables themselves are pure codecs and can be written earlier. Add the version byte here.
8. **Q5 airtime + round timing.** Needs Q6, Q8 and Q9. Pin it with the encoder-output CTest.
9. **Q3 link CFO.** Last because it:
   - needs per-sender identity (plan §2 item 2) to be per path;
   - needs Q4's band plan for the derived bounds and Q2 for the residual sigma;
   - carries the most invariants (INV-CFO-006/007/008).

Q3 and Q7 both need "whose frame is this?" (plan item 2) before they can be per path.

---

## 1. SNR scales

The codebase uses at least ten distinct scales. Each site below says which one it uses.

- **InBand**: power through the reference FIR (101 taps, 50-2950 Hz), with noise bandwidth B = 2606.1 Hz at 48 kHz (`include/ultra/dsp.hpp:36-47`, `src/dsp/filters.cpp:44-60`).
- **PerCell**: per-carrier or per-symbol Es/N0.
- **EvmReading**: the decision-directed EVM a frame reads.
- **True/MIESM**: the per-cell true SNR from the EVM model, and the mutual-information effective SNR.
- **Physical-payload**: (P_rx - N)/N over the training or data span.
- **Physical-chirp**: the chirp span with the sender's lift removed.
- **Control**: the reading of a DBPSK CONNECT frame (clipped at h = 6).
- **Data**: the reading of a DBPSK DATA frame (clipped at h_data). It sits +2.94 dB over Control.
- **DBPSK-equivalent**: a 16-FSK reading minus 6.5 dB.
- **Dial**: the simulator's `--snr-db`. The noise is sized from the reference power 0.3048², and under `--tx-model hardware` the burst peak sits 0.7 dB above the dial.
- **SyncScore**: a chirp correlation score expressed in "dB". It is not an SNR.
- **Wire**: the 0.25 dB SNR byte and the tone CONNECT_ACK's 2 dB field.

### Sites

**A. Estimators** (15 in production on the receive side, 1 on the transmit side, 1 in a tool)

| # | file:line | what it computes | inputs | scale / units / reference | callers (file:line) |
|---|---|---|---|---|---|
| E1 | src/psk/multi_carrier_dpsk.cpp:1624 (FIRs :1660-1664, result :1747-1753) | MC-DPSK training SNR: 10log10(P_sig/P_resid), clamped to [-20, 60] | training span; refit signal vs residual, both through the 50-2950 FIR | InBand ratio on the DPSK training. Also computed on 16-FSK frames, whose training is DPSK, and not shifted for them | mc_dpsk_waveform.cpp:212-214. Then streaming_sync_acquisition.cpp:288-292 routes it as MCDPSK_IN_BAND when the decode fails |
| E2 | src/psk/multi_carrier_dpsk.cpp:1734-1741 | physical SNR (P_rx - N)/N over the training span; presence gate P_rx > 2N | training span; noise_ref_rms_ = max(gap ref, idle floor) | Physical-payload, dB | streaming_sync_acquisition.cpp:68-74 feeds the decoder's physical ring and frame_physical. Then modem_protocol_binding.hpp:83,95 passes it to Connection pool physical_db |
| E3 | src/psk/multi_carrier_dpsk.cpp:1508-1540 | physical SNR over the data span: 16-FSK frames and data-only continuations | data span, noise_ref_rms_ | Physical-payload. For 16-FSK, minus kMfskOverDbpskReadingDb (:1536) | the same as E2 |
| E4 | src/psk/multi_carrier_dpsk.cpp:1757-1866 | DPSK data-aided SNR: block-averaged decided phase error, mean_rho·nc·Rs/B | cached phases, the tracker's theta/psi | InBand via B (:1855-1857) | waveform :218/:294. Routed when the decode succeeds (streaming_sync_acquisition.cpp:288-292). The only population admitted to the entry pool (connection_policy_connect_snr.hpp:83-95) |
| E5 | src/psk/multi_carrier_dpsk.cpp:837-849 | 16-FSK data-aided SNR: (a²/s2)·Rs/B - 6.5 | EM tone amplitude, median noise | DBPSK-equivalent (Control) | the same as E4 |
| E6 | src/psk/multi_carrier_dpsk.cpp:1990-2051 | noise-bin SNR nc·γ_eff·Rs/B, plus the ratio of the means | noise bins (N4) | InBand | **none**: accessors at multi_carrier_dpsk_demodulator.hpp:92-95 have no caller. Log only |
| E7 | src/ofdm/channel_equalizer_lts.cpp:24-203 | OFDM meter: debiased per-carrier SNR + 10log10(2Nc/N) + 9.642 dB, then a dB EMA | LTS power and noise (max(guard, 2·lts_diff), :700-704) | InBand (published as "OFDM_BROADBAND") | lts.cpp:706 (measured), **lts.cpp:725 (1-LTS fallback with noise = S/31.6, i.e. an assumed 15 dB)**. Readers: ofdm_stream_processor.cpp:141-145, then streaming_sync_acquisition.cpp:88-90,112-123 |
| E8 | src/ofdm/channel_equalizer_lts.cpp:649-684 | estimated_snr_linear = S/lts_noise_var | LTS pair | PerCell, from a noise that is σ²_bin/2, so it reads 3 dB high (noise_variance_contract.hpp I1) | ofdm_stream_processor.cpp:137 (OFDM_INTERNAL), then streaming_burst_interleave.cpp:1583-1590 (log gate) |
| E9 | src/ofdm/channel_equalizer_pilot.cpp:943-981 | pilot temporal SNR, an EMA (α 0.3, demodulator_impl.hpp:62) into estimated_snr_linear | pilot H differences | PerCell (internal) | the same reader as E8 |
| E10 | src/ofdm/channel_equalizer_equalize.cpp:231-276 and demodulator_impl.hpp:109-117 | DD EVM SNR, gain-corrected: S_dd/(S_dd - S_de²/S_ee) | equalized cells and their decisions | EvmReading | ofdm_stream_processor.cpp:46-56,157. Feeds the rate selector (Connection::setBurstFrameEvms, connection.hpp:805) and the monitor (monitor_station.cpp:706) |
| E11 | src/ofdm/effective_snr.hpp:136-173 | per-carrier true SNR via dd_evm, then the MIESM effective SNR | per-carrier S_dd/S_ee/S_de | True/MIESM | the rate selector (setBurstFrameEvms carriers) |
| E12 | src/gui/modem/idle_noise_snr_estimator.cpp:91, :124-133 | idle SNR: kModemReferencePower over the window noise, an EMA in dB, then + 10log10(P_sig/P_ref) | N1; P_sig from the last chirp (streaming_sync_acquisition.cpp:1265) | InBand, chirp-referenced | streaming_sync_acquisition.cpp:78-81 (IDLE_IN_BAND); the operator meter (modem_types.hpp:52-71) |
| E13 | src/gui/modem/streaming_sync_acquisition.cpp:1175-1268 | chirp-span physical: (P_c - N)/lift over N. lift = measured chirp/training ratio over a design ratio of N_carriers/4, clamped to [1, 4] | chirp, training, raw gap N2 | Physical-chirp. Equals training power + 10log10(N/4): **+3.0 dB for 8 carriers**, 0 dB for 4 | notePhysicalSnrSample (:1261) into the physical ring |
| E14 | src/gui/modem/streaming_ofdm_decode.cpp:3011-3013 | sync "SNR" = (corr - 0.15)/0.03, clamped to [-5, 30] | chirp correlation | SyncScore | streaming_sync_acquisition.cpp:1335-1336. Stored in result.snr_db and sync_quality_db (:77) |
| E15 | src/gui/modem/streaming_burst_interleave.cpp:1150-1200 | ALC headroom: 20log10(data_rms/idle floor) | broadband data RMS, N1 floor | mixed: broadband over InBand (the comment at :1170-1174 admits it) | ALC verdict |
| E16 | tools/measure_ack_fer.cpp:1187, link_abstraction.hpp:16-35 | EESM gamma = \|H\|²/noise_var | demodulator estimate | PerCell, "~11 dB above dial" (link_abstraction.hpp:20-25) | the tool only |
| E17 | src/gui/app.cpp:3345-3387 | transmit PAPR offset: EWMA(0.3) of the median 50 ms in-band level, MC-DPSK handshake vs OFDM data | own transmitted bursts (sim::measureTxBurstInBandRms) | dB difference between the TX waveforms | Connection::setTxPaprOffsetDb (connection.hpp:824). **GUI only** |

**B. Conversions and offset constants** (17)

| # | file:line | what | value | callers |
|---|---|---|---|---|
| C1 | src/protocol/connection_policy_connect_snr.hpp:25 | kMcDpskReadingBelowChannelDb (Control vs Dial on a peak-limited TX) | 5.4 dB | connection_policy_selection.hpp:221-225 (16-FSK crossover); tone_ack_staircase.hpp:113-114 |
| C2 | src/psk/multi_carrier_dpsk_config.hpp:19 | kMfskOverDbpskReadingDb (16-FSK over DBPSK Control) | 6.5 dB | multi_carrier_dpsk.cpp:845, :1536 |
| C3 | src/protocol/connection_policy_selection.hpp:263-268 | OFDM vs MC-DPSK prior: peak-normalized 1.0 dB / peak-controlled -2.9 dB | 1.0 / -2.9 | app.cpp:3342 (GUI prior); tools/ultra_tnc.cpp:811 (TNC, prior only) |
| C4 | src/gui/app.cpp:3376-3386 | live PAPR offset = tx_level_mcdpsk - tx_level_ofdm | measured | connection_handlers.cpp:523-527; connection_follow.cpp:301-310 |
| C5 | src/ofdm/peak_control.cpp:105-111 | DBPSK Data over Control: G(h_data) - G(6) on the MC-DPSK curve | +2.94 dB (computed) | connection_follow.cpp:298-301 (16-FSK readings only) |
| C6 | src/ofdm/peak_control.cpp:65-72 | MC-DPSK tone-band threshold: -6 dB DBPSK floor, +2.5 for DQPSK, + 10log10(3000/tone_bw) | -6 / 2.5 / **3000 Hz nominal** | chooseHeadroom for MC-DPSK; C5 |
| C7 | src/ota_channel_core/ota_channel_core/models.hpp:19-26; src/sim/channel_calibration.hpp:24-45 | broadband↔InBand: 0.10858718 and 9.64221445 dB, **hard-coded** | 9.642 dB | lts.cpp:131,182; models.cpp:249-252 (sim noise) |
| C8 | src/dsp/filters.cpp:44-60 | B computed from the FIR, cached per sample rate | 2606.1 Hz | multi_carrier_dpsk.cpp:841,1857,2040; streaming_mcdpsk_decode.cpp:233,506,811,822,1071 |
| C9 | src/ofdm/channel_equalizer_lts.cpp:126-131, :177-182 | PerCell → broadband via 2Nc/N_fft | -9.38 dB (59/1024), -16.88 dB (21/2048) | E7 |
| C10 | src/protocol/connection_policy_connect_snr.hpp:334, 363-375, 383-385, 403-466 | flat fade basis 5.0; affine 19.55 - r clamped to [2, 11]; physical cap margin 2.0; AWGN tolerance 1.0; dialEquivalentSnrDb; connectSelectionSnrDb | — | connection_handlers.cpp:491-494, 1707-1711; connection_follow.cpp:281-283 |
| C11 | src/protocol/waveform_selection.hpp:25, 44, 66, 109-115 | entry floors 14 / 0.5 / 2.0 (Control scale, after PAPR); follow floors 2.5 / 5 (Data scale) | — | selectLadderRung, ofdmFollowFloorShiftDb (connection_follow.cpp:307) |
| C12 | src/protocol/connection_policy_rungs.hpp:59-64; streaming_mcdpsk_decode.cpp:801-823 | MC-DPSK up-margins 3 / 11 / 6.02 dB; noise added as (f-1)·P·24000/B | — | the up-margin re-decode |
| C13 | src/gui/modem/streaming_sync_acquisition.cpp:1214-1258 | chirp lift prior 4.0 (6.02 dB), design N/4, clamped to [1, 4] | — | E13 |
| C14 | src/ofdm/effective_snr.hpp:156-167 | readingAtTrueSnrDb / trueSnrAtReadingDb | table | E11; ofdm_stream_processor.cpp:83 |
| C15 | src/protocol/frame_v2.hpp:373-381; src/protocol/connect_ack_tone.hpp:59-60, 73-74 | wire SNR: 0.25 dB steps, truncated, floor -20 = stale sentinel; tone CONNECT_ACK: 2 dB steps, rounded, floor -20, no sentinel | — | frame_v2.cpp:731,1117,1161; packConnectAckWord |
| C16 | tools/gui_qso_scenario.sh:293 | the gate's own OFDM floors | 2.5 / 5 / 14 (Dial) | timeout ceiling |
| C17 | tools/mfsk_proto.cpp:167 | peak SNR × 3000 Hz × T (debug) | 3000 Hz nominal | debug print |

**C. Consumers that hold or compare several scales** (12)

| # | file:line | what | scales mixed | callers |
|---|---|---|---|---|
| M1 | src/protocol/connection.hpp:688-701, 712-720, 1029 | measured_snr_db_: a single scalar holding whichever reading came last | Control/Data/DBPSK-equivalent (E1/E4/E5), InBand OFDM (E7), idle (E12), NONE (TNC config, tools/ultra_tnc.cpp:814) | rateSelectionSnrDb fallback :918-921; decisionSnrDb :968-970 |
| M2 | src/protocol/connection.hpp:949-955 | wireSnrDb: clustered dB mean with handshake_only=false | MCDPSK data-aided + OFDM_BROADBAND in one mean | MODE_CHANGE embeds (connection_rate.cpp:143,1103,1110) |
| M3 | src/gui/modem/streaming_decoder.hpp:625-658 (ring of 8, :1645) | "physical" ring: linear mean and dB spread | E2/E3 (Physical-payload, N = max of gap and floor), E13 (Physical-chirp, N = raw gap), E7 (OFDM meter, streaming_sync_acquisition.cpp:120) | entry cap connection_handlers.cpp:491-494, 1707-1711 (via setPhysicalChannelStats, connection.hpp:755); excludeImplausibleUsableSnr :350-364 |
| M4 | src/protocol/connection_follow.cpp:272-283 | follow pick: physical evidence from the pool's per-reading physical_db | E2/E3 only. Same formula as the entry pick, different evidence | sessionLadderPick |
| M5 | src/gui/modem/tone_ack_staircase.hpp:57-68, 85-121 | median ring of 5 over IDLE/OFDM/MCDPSK readings; the branch follows the LAST source | InBand OFDM and Control in one median | ACK duration |
| M6 | src/gui/modem/monitor_station.cpp:704, 725 | monitor reports result->snr_db without its source | could be SyncScore | monitor log / TNC MONITOR (tnc_monitor.cpp:117) |
| M7 | src/gui/app.cpp:696 | peer SNR counted valid only when ≥ 0 dB | wire floor is -20 | status bar :2381-2383 |
| M8 | src/gui/modem/streaming_sync_acquisition.cpp:350-364 | "usable > channel" exclusion with a literal 2.0 margin | E4 Control (5.4 dB under Dial) vs the mixed ring M3 | populateMcDpskDecodeMetrics :312 |
| M9 | src/ofdm/channel_equalizer_pilot.cpp:343-348 | pilot magnitude noise CV² = 0.25/SNR | uses InBand E7 for a per-pilot (PerCell) quantity | pilot fading index |
| M10 | src/gui/modem/streaming_burst_interleave.cpp:1170-1189 | ALC headroom | broadband over InBand | ALC |
| M11 | tools/ultra_tnc.cpp:808-811 vs src/gui/app.cpp:3345-3387 | TNC sets a fixed PAPR prior; GUI learns it live | — | the connect pick |
| M12 | src/protocol/connection.hpp:1029 vs tools/ultra_tnc_config.hpp:42 + ultra_tnc.cpp:814 | default SNR seed: GUI 15 dB, TNC 20 dB (source NONE, which acceptsRateSelectionSNR admits) | — | rateSelectionSnrDb fallback |

Three source predicates that should be one:
- `connection.hpp:896-900` (admits NONE)
- `modem_types.hpp:39-43`
- `tone_ack_staircase.hpp:57-59` (rejects NONE)

### Disagreements

- **The physical ring holds three references, 3 dB apart.** E13 (`streaming_sync_acquisition.cpp:1257`) stores training power × N/4: +3.01 dB over E2's training-span reading of the same frame, for the 8-carrier wideband profile. E2 uses N = max(gap, idle floor) (`:1144-1152`); E13 uses the raw gap (`:1203`). E7, a different estimator altogether, enters at `:120`. The entry cap `connection_handlers.cpp:491-494` takes the linear mean of this mix plus 2.0 dB as its "dial-convention" bound. The follow (`connection_follow.cpp:273`) bounds the same formula with E2/E3 only. So **entry and follow bound one formula by two different physical evidence sets.**
- **Four constants for one TX-chain fact**, set independently:
  - Control vs Dial: 5.4 (`connect_snr.hpp:25`).
  - 16-FSK vs Control: 6.5 (`multi_carrier_dpsk_config.hpp:19`). Its comment derives it from "DBPSK 5.3-5.8 below, 16-FSK 0.4-0.7 above", i.e. 5.7-6.5.
  - Data vs Control: +2.94, computed (`peak_control.cpp:105`).
  - OFDM vs Control: -2.9 measured, 1.0 without peak control (`connection_policy_selection.hpp:263-264`).

  All four depend on the control clip (`kMcDpskControlHeadroomDb` 6, `peak_control.hpp:54`), the data clip and peak normalization. Change one of those and four constants in four files go stale. Only C4 is learned, and only in the GUI (`app.cpp:3345`); the TNC keeps the prior (`ultra_tnc.cpp:811`).
- **Entry floors and follow floors are on different scales.** Entry is 0.5/2.0 on Control (`waveform_selection.hpp:44,66`); follow is 2.5/5 on Data (`:109-110`). The follow adds +2.94 to 16-FSK readings only (`connection_follow.cpp:298-301`). A DQPSK data reading gets no conversion; whether DQPSK data sits on the DBPSK Data scale is not verified. The gate script uses a third set, 2.5/5/14 on Dial (`gui_qso_scenario.sh:293`).
- **Two forms of the same geometric conversion:**
  - MC-DPSK: Es/N0 → InBand by `Rs·nc/B`, with B computed (`multi_carrier_dpsk.cpp:840,1857,2040`).
  - OFDM: PerCell → broadband by `2Nc/N`, then +9.642 dB hard-coded (`lts.cpp:126-131` + `models.hpp:26`).

  The values agree at 48 kHz (2·2606.1/48000 = 0.10859). But the OFDM constant is fixed at 48 kHz while `inBandNoiseBandwidthHz` caches per rate.

  Three nominal-bandwidth stragglers remain:
  - `peak_control.cpp:69` (3000 Hz)
  - `tools/mfsk_proto.cpp:167` (3000 Hz)
  - `spectral_carrier_sense.hpp:9` comment (2900 Hz)
- **A 16-FSK frame routes two scales under one tag.** On a failed decode the training SNR E1 is taken on the DPSK training, unshifted. On a successful decode the data-aided E5 is minus 6.5 dB. Both go out as MCDPSK_IN_BAND (`streaming_sync_acquisition.cpp:288-292`). Whether they coincide is not verified.
- **M1/M2 put readings from several scales into one scalar and one wire mean.** OFDM InBand readings and MC-DPSK Control/Data readings enter `measured_snr_db_` (`connection.hpp:693,720`) and the `wireSnrDb` mean (`:951-955`) unconverted. On a follow crossing, the fallback scalar jumps by the scale gap.
- **M5, tone ACK staircase.** It takes the median over a ring mixing OFDM InBand and MC-DPSK Control readings (`tone_ack_staircase.hpp:89-92`). It then applies +5.4 to the median only if the latest source is MC-DPSK (`:106-114`).
- **The OFDM 1-LTS fallback publishes an assumed SNR as a measurement.** `lts.cpp:723-727` sets noise = S/31.6 and calls updateLastSNREstimate with α = 1.0: the meter and OFDM_BROADBAND read ~15 dB whatever the channel is. Whether a production frame reaches it is not verified. The fitted_common_gain branches (`lts.cpp:166,191`) are unreachable: no caller passes true (`:706,725`).
- **E8 and E7 disagree by 3 dB on the same LTS** (I1, `noise_variance_contract.hpp:76-95`). E8/OFDM_INTERNAL uses σ²_bin/2 (`lts.cpp:654`); the meter uses 2× that, or the guard bins (`:700-704`).
- **M9 uses an InBand reading for a per-pilot quantity.** `pilot.cpp:343-348` corrects the pilot CV with E7. From C9, InBand = PerCell + 0.26 dB at 59/1024 but PerCell - 7.24 dB at 21/2048. At 500 Hz the noise term is overstated ~5.3× (computed, not measured).
- **The DQPSK-over-DBPSK gap appears three ways:**
  - +1.0 dB used by the pick (`connection_policy_selection.hpp:199-200`), against the +2.5 its comment states (`:176`).
  - 2.5 in `peak_control.cpp:67`, citing "connection_policy.hpp".
  - 6.02 in `connection_policy_rungs.hpp:63`.
- **The stale sentinel is written three ways:**
  - The code uses -20 dB (`frame_v2.hpp:373`, `connect_snr.hpp:257`; "n/a" at ≤ -19.5).
  - Comments say -10 dB (`connection.hpp:946,958`, `app.cpp:740`).
  - `app.cpp:696` treats any peer SNR < 0 dB as invalid. A valid -5 dB 16-FSK session's wire SNR is hidden.

  The tone CONNECT_ACK field (2 dB, rounded) has no sentinel at all (`connect_ack_tone.hpp:73-74`). The v2 byte truncates instead of rounding (`frame_v2.hpp:376`).
- **SyncScore leaks into SNR slots.** E14 writes `result.snr_db = (corr-0.15)/0.03` (`streaming_mcdpsk_decode.cpp:1302-1304`, `streaming_ofdm_decode.cpp:3020-3021`). The monitor reports it as SNR (`monitor_station.cpp:704`).
- **The physical-cap margin 2.0 is written twice:** `connect_snr.hpp:383` and a literal at `streaming_sync_acquisition.cpp:355`.
- **A stale reference:** `link_abstraction.hpp:20-25` still explains its gamma by "the +8.70 dB anchor scale offset", which was deleted 2026-12-06 (`latent_rate_controller.hpp:51-52`).
- **E6 is a dead estimator:** computed every DPSK frame, read only by its own log.

### Proposed single home

`src/measure/snr_scale.hpp/.cpp` (layer: measurement; no protocol includes):

```cpp
namespace ultra::measure {
enum class SnrRef   : uint8_t { InBand, PerCell, EvmReading, SyncScore };
enum class SnrBasis : uint8_t { Payload, Control, Data, Chirp, Ofdm };  // what signal the reading is on
struct SnrReading { float db; SnrRef ref; SnrBasis basis; SnrEstimator est; bool data_aided;
                    uint64_t sample_abs; uint32_t src_hash; };
float esN0ToInBandDb(float esn0_db, double symbol_rate, int carriers, double fs);   // uses InBandFilter::B (Q4)
float perCarrierToInBandDb(float pc_db, int carriers, int fft_size, double fs);
struct TxLevelModel {                    // every TX-chain offset in one place, prior + learned
  float control_below_channel_db, mfsk_over_dbpsk_db, data_over_control_db, ofdm_vs_control_db;
  static TxLevelModel prior(bool peak_limited_tx, bool peak_control);
  void learn(const TxBurstLevels&);      // moved out of App so GUI, TNC, CLI share it
};
float toChannelDb(const SnrReading&, const TxLevelModel&);   // every comparison goes through this
bool  isPhysicalSnr(const SnrReading&);                       // the one source predicate
}
```

- **Become callers (producers):**
  - E1-E5 and E7 build `SnrReading`. Their geometry goes through `esN0ToInBandDb` / `perCarrierToInBandDb` (`multi_carrier_dpsk.cpp:840,1855,2038`; `lts.cpp:126,177`).
  - E12 and E13 do the same.
  - E17 / C4 move into `TxLevelModel::learn`, out of `app.cpp`.
- **Become callers (consumers):**
  - M1, M2, M3/M4 (one physical-evidence store holding `SnrReading`s, keyed by basis), M5 and M8 convert with `toChannelDb` before comparing.
  - The entry and follow floors (C11) become one channel-scale table, once re-measured on it.
  - C1 and C10 read `TxLevelModel`.
  - The monitor (M6) prints the reading's ref.
- **Deleted:**
  - `kMcDpskReadingBelowChannelDb`, `kMfskOverDbpskReadingDb`, `kPeak*OfdmBelowMcDpskDb`, `mcDpskDbpskDataOverControlReadingDb` as free constants (all become `TxLevelModel` fields).
  - The hard-coded 0.10858718 / 9.64221445 in `models.hpp:25-26` (computed from the Q4 filter) and `sim::broadbandToInBandSnrDb`.
  - The three source predicates.
  - E6 (or give it a consumer).
  - The `lts.cpp:725` assumed-15 dB meter publish, and the unreachable fitted_common_gain branches.
  - The literal 2.0 at `streaming_sync_acquisition.cpp:355`.
  - The gate's copy of the floors (`gui_qso_scenario.sh:293`), which should read the code's table.
- **Wire quantizers** (C15) move to the wire-format home (Q8) with one sentinel rule.

### Not verified

- Whether a 16-FSK frame's training SNR (E1, unshifted) lands on the scale of its data-aided SNR (E5, -6.5).
- Whether production OFDM ever runs the 1-LTS fallback (`lts.cpp:719-728`).
- Whether DQPSK DATA readings need a data-over-control shift (C5 is computed for DBPSK only).
- The real-world size of M9 at 500 Hz (the 7.24 dB is computed from code geometry, not measured).
- Which consumers compare EVM readings (E10/E11) against InBand thresholds. I found none, but did not trace every rate-selector input.
- tools/*.py: only `measure_analog_path.py:53` (a 300-2900 Hz band) computes a band-limited level. The others parse logs.

## 2. Noise floor

### Sites

**A. Receiver noise floor: the absolute level judged across frames** (3 estimators, plus a second instance of one in the monitor)

| # | file:line | what it computes | inputs | statistic / window / band | callers (file:line) |
|---|---|---|---|---|---|
| N1 | src/gui/modem/idle_noise_snr_estimator.cpp:47-101, :135-147; config hpp:19-25 | idle floor: in-band power per 200 ms window; EMA α 0.3 (dB); min over the last 15 windows (3 s) | idle audio, only when the decoder is SEARCHING and idle learning is on (streaming_decoder.cpp:341-357); the boot prefix ≤ 1 s before the first chirp (streaming_sync_acquisition.cpp:1086-1096) | mean per window, then a min; its own FIR built from Config 50/2950/101 | E12; burst-ref floor (streaming_sync_acquisition.cpp:1146-1152); ALC (streaming_burst_interleave.cpp:1170-1185) |
| N2 | src/gui/modem/streaming_sync_acquisition.cpp:1104-1130 | burst-time noise: in-band RMS over the centre 60 % of the inter-chirp gap (≥ 10 ms), plus its sample count | the gap after a dual chirp | mean over ~60 ms; inline FIR 101/50/2950/48000 (:1118) | raised to max(gap, N1 floor) → waveform_->setNoiseReferenceRMS (:1144-1152) → E2/E3. Raw at :1203 (E13), streaming_mcdpsk_decode.cpp:222-233, 499-506, 798-811, 1058-1071 |
| N3 | src/audio/spectral_carrier_sense.hpp:57-75 (+ .cpp) | per-bin floor: 30th percentile of 48 non-overlapping blocks (4.1 s) of 4-averaged Hann 2048-point periodograms; censored learning; 40 s relearn | all receive audio, steady_clock timestamps | percentile; band **200-2900 Hz**; per bin | carrier sense busy/active (modem_engine.hpp:851; modem_carrier_sense.cpp); NoiseFloorShape → streaming_decoder.cpp:543-544, streaming_ofdm_decode.cpp:804-810 → ping_gap_spectral.hpp:375-405 |
| N3' | src/gui/modem/monitor_runner.hpp:97 | a second SpectralCarrierSense on the monitor's audio | — | — | the monitor |

**B. Frame-internal noise: the noise inside one frame, per waveform** (15)

| # | file:line | what | statistic | consumers |
|---|---|---|---|---|
| N4 | src/psk/multi_carrier_dpsk.cpp:1869-1904 (plan), :936-946, :1951-1980 | DPSK noise bins: one Hann bin m = floor(spacing/2) symbol-rate bins above each carrier (and one below the lowest); per symbol; empirical-Bayes profile | mean of bins per symbol, then shrunk | LLR weights (:1263); E6; lastNoiseVariancePerSample (:684) → up-margin test (streaming_mcdpsk_decode.cpp:816-823); fading noise correction (:797-802) |
| N5 | src/psk/multi_carrier_dpsk.cpp:480-512, :1928-1948 | 16-FSK: median of the non-maximal tones per symbol, Rényi-unbiased | median | 16-FSK LLRs; E5; :684 |
| N6 | src/psk/multi_carrier_dpsk.cpp:966-987, :1194-1225, :1246-1249 | DPSK decided phase-error variance → LLR scale 2/σ, σ² floor 0.01, cap 20 | mean of squared error | MC-DPSK soft bits |
| N7 | src/psk/multi_carrier_dpsk.cpp:1660-1708 | training residual power through the in-band FIR | mean | E1 |
| N8 | src/ofdm/channel_equalizer_lts.cpp:648-683 | LTS pair: E\|H1-H0\|²/4 (= σ²_bin/2) | mean over carriers | noise_variance → MMSE, LLR, erasure gate, Wiener (noise_variance_contract.hpp:62-66); E8 |
| N9 | src/ofdm/channel_equalizer_lts.cpp:343-344, :622-627, :700-704 | guard-bin power (σ²_bin), then max(guard, 2·N8) | mean | the E7 meter |
| N10 | src/ofdm/channel_equalizer_pilot.cpp:795-812 | pilot H temporal difference | sum of \|ΔH\|² | E9 |
| N11 | src/ofdm/demodulator_constants.hpp:50; lts.cpp:723; pilot.cpp:811 | DEFAULT_SNR_LINEAR 31.6: assumed noise = S/31.6 | constant | noise_variance (1-LTS), E7 (lts.cpp:725), E9 |
| N12 | src/ofdm/measured_llr_noise.hpp:43-75 | measured total-error LLR variance: Student-t blend from the decision residual | moment ratio R | per-cell OFDM LLR |
| N13 | src/ofdm/demodulator_impl.hpp:109-117 | DD EVM residual S_dd - S_de²/S_ee | sum | E10 |
| N14 | src/waveform/tone_burst_ack/tone_burst_detector.cpp:148-215 | tone ACK per-candidate noise: up to 16 symbol windows each side, 3 of 4 tones kept (23/12 μ), plus unlit Costas cells; digital-silence windows skipped | mean in units of μ | candidate floor (:533-539) |
| N15 | src/gui/modem/ping_gap_spectral.hpp:118-130, :375-405 | PING-gap noise bins: **every whole bin ≥ 1 bin from carriers** (rectangular); per-bin noise from N3 through the Dirichlet kernel | — | PING / lock verdicts |
| N16 | src/gui/modem/handshake_mfsk.hpp:217-225 | M-FSK signature noise = the frame's mean tone energy | mean | signatureZ thresholds |
| N17 | src/sync/chirp_sync.hpp:515-535 | chirp correlation noise floor: max(buffer, local) noise-referenced correlation level | noise-referenced | chirp accept (:559) |
| N18 | src/waveform/ofdm_chirp_waveform.cpp:987-1006 | OFDM energy gate: RMS of the first 100 ms × 3 vs the loudest 100 ms block | mean | LTS search start |

**C. The definition the dial uses** (simulator)

| # | file:line | what | callers |
|---|---|---|---|
| N19 | src/ota_channel_core/models.cpp:98-103, :249-252; models.hpp:19-26; src/sim/channel_calibration.hpp:43-45 | noise σ = 0.3048·10^(-(snr - 9.642)/20); defines the in-band SNR convention | channel.cpp:41; models.cpp:391, 468, 494; RealHfLoop models.cpp:438-441 |

### Disagreements

- **Three estimators of one absolute floor, with three bands and three statistics, and no cross-check except N2 vs N1:**
  - N1: mean of 200 ms windows, then min of 15, 50-2950 FIR, learns only while SEARCHING.
  - N2: mean of one ~60 ms gap, 50-2950 FIR, one frame.
  - N3: 30th percentile of 48 blocks, per bin, 200-2900 Hz, learns from all audio with censoring.
- **N2 is used two ways in the same frame.**
  - Raised: E2/E3 get max(N2, N1 floor) (`streaming_sync_acquisition.cpp:1144-1152`).
  - Raw: E13 (`:1203`), the lost-first-frame tests (`streaming_mcdpsk_decode.cpp:229,504`), the burst-tail test (`:1069`) and the up-margin fallback (`:806`).

  On an S:N-tracking bench, where the comment at `:1135-1143` says the gap reads up to 6 dB low, the chirp-span physical and the presence tests run on the low value while the training-span physical runs on the floor. Those two physical readings then enter the same ring (M3).
- **Two noise-bin plans for one MC-DPSK frame:**
  - The demodulator: one Hann bin per carrier at m = floor(spacing/2), ≥ 2 bins clear (`multi_carrier_dpsk.cpp:1878-1891`, `kNoiseBinMinOffsetBins` `multi_carrier_dpsk_demodulator.hpp:333`).
  - ping_gap_spectral: every whole bin ≥ 1 bin clear, rectangular (`ping_gap_spectral.hpp:124-129`).
- **OFDM decode and meter noise differ by 2× (I1).**
  - Decode: N8 = σ²_bin/2 (`lts.cpp:683`).
  - Meter: max(guard, 2·N8) (`:700-704`).

  The 1-LTS fallback (N11) substitutes an assumed 15 dB in both (I2). Recorded in `noise_variance_contract.hpp:76-95`, unfixed.
- **The in-band FIR is built inline twelve more times (plus N1's own) for noise and level measurements:**
  - `streaming_sync_acquisition.cpp:1118,1190,1242`
  - `streaming_mcdpsk_decode.cpp:195,212,489,1060`
  - `ping_gap_spectral.hpp:446`
  - `multi_carrier_dpsk.cpp:1515,1660-1664`
  - N1's own Config

  The same constants exist three times: `dsp.hpp:45-47`, `tx_burst_normalization.hpp:48-50`, `idle_noise_snr_estimator.hpp:22-24`. (Overlaps Q4.)
- **N1 vs N3 on contamination.** N1's min-of-15 assumes contamination only adds power; N3 censors per bin against a noise law. When the decoder is not SEARCHING (a long OFDM session), N1 stops updating (`streaming_decoder.cpp:349-353`) and the ALC (`streaming_burst_interleave.cpp:1185`) reads a floor from before the session.
- **A station and its monitor each learn N3 from their own audio** (`modem_engine.hpp:851`, `monitor_runner.hpp:97`). Whether one process ever runs both on the same audio is not verified.
- **N6 LLR mapping is hand-set** (σ² floor 0.01, cap 20, scale 2/σ; `multi_carrier_dpsk.cpp:1246-1249`), while OFDM derives per-cell variance from a stated model (N12). These are two LLR noise models with different provenance.

### Proposed single home

`src/measure/noise_floor.hpp/.cpp` (one per receive chain; the monitor gets its own instance only if its audio differs):

```cpp
namespace ultra::measure {
struct NoiseRef { double power; size_t dof; uint64_t at_abs; };       // in-band power + chi-square dof
class ReceiverNoiseFloor {
 public:
  void observe(std::span<const float> rx, uint64_t sample_abs);        // all RX audio; per-bin censoring (today's N3 core)
  std::shared_ptr<const NoiseFloorShape> shape() const;               // per-bin floor (N3 → ping_gap, carrier sense)
  NoiseRef inBand() const;                                             // ∑ shape·|H_inband|² (Q4 filter): replaces N1
  NoiseRef span(std::span<const float> silent, uint64_t abs) const;   // a gap's in-band power (replaces N2)
  NoiseRef reference(const NoiseRef& gap) const;                       // ONE rule: max(gap, floor) with its dof
};
bool readsAsNoise(double power, size_t n, const NoiseRef& ref);         // today's inBandPowerReadsAsNoise
}
```

- **Become callers:**
  - E2, E3, E12, E13, the lost-first-frame and burst-tail tests (`streaming_mcdpsk_decode.cpp:222,499,1058`), the up-margin fallback (`:798`) and the ALC (`streaming_burst_interleave.cpp:1185`) all take `reference()` or `inBand()`.
  - Carrier-sense busy/active stays in `audio/` on top of `shape()`.
  - `binNoiseFor` (`ping_gap_spectral.hpp:375`) reads `shape()`.
- **Deleted:** `IdleNoiseSNREstimator`'s noise half (its SNR half becomes `inBand()` + the peer's chirp power via `snr_scale`), `sync_noise_ref_rms_` as a raw member, and the twelve inline FIR builds.
- **Stay local** (correctly per frame), but share stats helpers: N4-N18. The MC-DPSK `noiseLevelProfile` empirical-Bayes helper is a candidate to share with tone ACK and OFDM. One noise-bin plan should serve both N4 and N15. N8/N9/N11 get fixed inside OFDM through the `noise_variance_contract.hpp` types (I1/I2), not moved.

### Not verified

- Whether N1's not updating during long connected spells has been seen to mislead the ALC in practice.
- Whether the station and monitor N3 instances ever share a process and audio.
- The practical size of the max(gap, floor) vs raw-gap split outside S:N-tracking benches. The comment says gap == floor on real radios and OTASim.

### Dependencies (quantities 1 and 2)

- **SNR** needs:
  - Q4 (the in-band filter and B; the hard-coded 9.642).
  - Q2 (noise floor).
  - Q7 (the fading class keys the dial-equivalent basis and floors).
  - Q8 (the wire SNR quantizers and sentinel).
  - Q9 (the pool ages on `Connection::tick` elapsed ms; the readings should carry `sample_abs`).
- **Noise floor** needs:
  - Q4 (filter).
  - Q9 (`SpectralCarrierSense::observe/busy` default to `steady_clock::now()`, spectral_carrier_sense.hpp:108-120).

## 3. CFO (carrier-frequency offset)

Source: `.claude/worktrees/land-d` at 68bc2147. Sign convention everywhere in the receive path: CFO = received
carrier minus nominal, in Hz (chirp TX adds it to f_start, `chirp_sync.hpp:78`; `toBaseband` removes it with
phase increment -2*pi*f/fs, `channel_equalizer_baseband.cpp:25`; MC-DPSK correlator mixes at -(f_j + cfo),
`multi_carrier_dpsk_demodulator.hpp:348`; tone ACK hypotheses are tone + offset, `tone_burst_detector.cpp:46-47`).
No sign or unit mismatch was found; every site is Hz. The problems are copies, bounds and formulas.

Real count: **9 estimators** (2 dead/discarded), **18 store sites** (one of them, `CFOTracker`, holds 5 values
and exists twice per engine), **8 tracker/policy sites**, **5 bound/constant families**, **5 phase-wrap sites**.
"7 copies" undercounts: the session's CFO value alone is held in 11 places (S1-S6, S9-S14).

### Sites

**Estimators (E)**

| # | file:line | kind | what | inputs | units / reference | callers |
|---|---|---|---|---|---|---|
| E1 | src/sync/chirp_sync.hpp:261-280 | estimate | dual-chirp gap: `cfo = gap_error / (2 * fs/rate)`; kappa computed locally at :263-265; rejected beyond acquisition range :287-293 | up/down chirp peak positions | Hz, total CFO of the frame | `OFDMChirpWaveform::detectSync` ofdm_chirp_waveform.cpp:488-495; `MCDPSKWaveform::detectSync` mc_dpsk_waveform.cpp:122-128 |
| E2 | src/waveform/ofdm_chirp_waveform.cpp:921-927 | estimate | structure detector LTS-pair rotation: `measured = known + arg(+-slts)/(2*pi*Ls/fs)` | LTS1/LTS2 correlation, searched at known CFO | Hz total; range +-fs/(4Ls) (marker decision) | streaming_sync_acquisition.cpp:1470-1475 (used only when tracker not established) |
| E3 | src/waveform/ofdm_chirp_waveform.cpp:1300-1315 | estimate | warm `detectDataSync` LTS-pair rotation: `known + arg(own_rotation)*fs/(2*pi*L)` | S-C-style LTS pair metric | Hz total; comment :1307-1311: valid only +-fs/(4L) = +-10.7 Hz wideband | same as E2 |
| E4 | src/ofdm/channel_equalizer_lts.cpp:415-453, 469-492 | estimate+update | demod LTS residual: sum of unit(h1*conj h0), `r = arg/(2*pi*T)`; sigma from coherence (lts_cfo::residualSigmaHz :469), K*r applied to `freq_offset_hz` :492; step hypothesis :484-489 | per-carrier LTS H after NCO at decode CFO | Hz residual relative to the NCO value | `OFDMDemodulator::getFrequencyOffset` -> ofdm_chirp_waveform.cpp:1463 |
| E5 | src/ofdm/cpe_cfo.hpp:76-100 (fed by channel_equalizer_pilot.cpp:658-681) | estimate | CPE trajectory regression slope + its standard error | per-symbol pilot common phase vs LTS reference | Hz residual over the frame | ofdm_stream_processor.cpp:228-235 -> streaming_ofdm_decode.cpp:1166-1183 (control certify), :2658; ofdm_chirp_waveform.cpp:1464 (log) |
| E6 | src/ofdm/ofdm_sync.cpp:29 (gate ofdm_stream_processor.cpp:404-410) | estimate | training-symbol CFO when no chirp CFO and `|freq_offset_hz| < 0.1` | training symbols | Hz | unreachable via `OFDMChirpWaveform::process`, which always sets the flag (ofdm_chirp_waveform.cpp:1397 -> ofdm_stream_processor.cpp:256-263) |
| E7 | src/psk/multi_carrier_dpsk.cpp:231-262 | estimate (discarded) | MC-DPSK training residual, clamped +-100 Hz :262 | 2 training symbols | Hz | `processGotChirp` restores the chirp value right after, :1585-1589 |
| E8 | src/psk/multi_carrier_dpsk.cpp:1013-1075 | estimate (in-frame) | `fitClockOffsetRotation`: per-carrier phase drift `a + b*f`; `a` = dial CFO rad/symbol :1061; deadband 0.035 rad :1069 | decided DPSK symbols | rad/symbol (logged as Hz) | applied inside the frame only (:892-906); never fed to the tracker |
| E9 | src/waveform/tone_burst_ack/tone_burst_detector.cpp:433-440, 665-667 | estimate | tone ACK: winner of hypotheses `prior + shift + j*step`, step = 1000/(2*symbol_ms) (tone_burst_detector.hpp:145-147) | tone ACK audio, prior + half-width | Hz, reverse link | streaming_decoder.cpp:216-227; modem_protocol_binding.hpp:295-298 -> modem_engine.cpp:864-881 |

**Stores (S)**

| # | file:line | kind | what | written at | read at |
|---|---|---|---|---|---|
| S1 | src/sync/cfo_tracker.hpp:426-439 | store+tracker | `CFOTracker`: tracked `cfo_`, `certified_cfo_`, `session_reference_cfo_`, 5-slot `chirp_pool_` (median), `pending_step_cfo_`; one per `StreamingDecoder` (streaming_decoder.hpp:1724), two per engine (modem_engine.cpp:1250-1253) | streaming_sync_acquisition.cpp:1363-1367, 1482-1492; streaming_ofdm_decode.cpp:1175, 1183, 2153, 2216, 2536, 2645, 2669; streaming_burst_interleave.cpp:214, 448, 495, 606, 914, 1109, 1394; streaming_decoder.cpp:1032-1033, 1868; streaming_decoder.hpp:504-506 | streaming_sync_acquisition.cpp:818, 827, 847; streaming_ofdm_decode.cpp:281-296; streaming_decoder.cpp:216-218, 466-486 |
| S2 | src/gui/modem/streaming_decoder.hpp:1677 | store | `sync_cfo_`: the frame's decode CFO | streaming_sync_acquisition.cpp:1334; streaming_ofdm_decode.cpp:1177, 2227, 2537, 2670; streaming_decoder.cpp:1034 | streaming_ofdm_decode.cpp:522 (decode CFO), 832 (PING gap), 2144; streaming_mcdpsk_decode.cpp:436, 689, 862, 908 |
| S3 | streaming_decoder.hpp:1706, 1709 | store | `sync_chirp_cfo_hz_` (raw chirp), `sync_cfo_step_hypothesis_hz_` | streaming_sync_acquisition.cpp:1338-1348 | streaming_mcdpsk_decode.cpp:312-319; streaming_decoder.hpp:1274 |
| S4 | streaming_decoder.hpp:2251 | store | `burst_cfo_` (duplicates tracked() after each ingest) | streaming_ofdm_decode.cpp:2144, 2155; streaming_burst_interleave.cpp:595, 607, 915, 1109 | streaming_burst_interleave.cpp:858, 914 |
| S5 | streaming_decoder.hpp:2285, 2289 | store | `mc_burst_cfo_`, `mc_burst_step_cfo_hz_` | streaming_mcdpsk_decode.cpp:45, 340 | streaming_mcdpsk_decode.cpp:330-334 |
| S6 | streaming_decoder.hpp:1670 | store | `pending_handshake_mcdpsk_connect_.cfo_hz` (half-open CONNECT) | streaming_decoder.cpp (arm) | streaming_decoder.cpp:885, 1032-1034 (tracker reset + store) |
| S7 | streaming_decoder.hpp:2133 | snapshot | `cfo_before_frame_walk_` | streaming_ofdm_decode.cpp:2628 | :2645 (`restoreWalk`) |
| S8 | streaming_decoder.hpp:1228-1229, 2368 | store | `tone_ack_offset_hz_`/`_halfwidth_hz_`, `tone_ack_handshake_prior_hz_` | streaming_decoder.cpp:225-226; streaming_decoder.hpp:354-357 | streaming_decoder.cpp:463-503 |
| S9 | src/gui/modem/modem_engine.hpp:863-866 | store | `peer_cfo_hz_` + `peer_cfo_known_` (handshake seed) | modem_dual_listen.cpp:76-78, 226-228; reset modem_mode.cpp:357-358 | modem_mode.cpp:289-291 (primary only); modem_dual_listen.cpp:387-388 (listener, at configure) |
| S10 | modem_engine.hpp:871-872 | store | `reverse_tone_cfo_hz_` + half-width (tone CONNECT_ACK) | modem_engine.cpp:874-876; reset :771-772, modem_mode.cpp:361-362 | modem_engine.cpp:849-854 -> S8 |
| S11 | src/waveform/ofdm_chirp_waveform.cpp:319-323, 494-495, 946-947, 1297-1298, 1473-1475 | store | `cfo_hz_`, `last_cfo_`/`has_last_cfo_`; `estimatedCFO()` :1544-1553 | the above | every `waveform_->estimatedCFO()` caller (streaming_ofdm_decode.cpp:1171, 2151, 2215, 2535; streaming_burst_interleave.cpp:605, 913, 1109) |
| S12 | src/ofdm/demodulator_impl.hpp:239-249 | store | `freq_offset_hz`, `chirp_cfo_estimated`, `cfo_prior_sigma_hz`, `last_lts_step_cfo_hz` | ofdm_stream_processor.cpp:242-263, 409, 573; channel_equalizer_lts.cpp:492 | channel_equalizer_baseband.cpp:25-50; ofdm_stream_processor.cpp:168 |
| S13 | src/waveform/mc_dpsk_waveform.hpp:194, 209 | store | `cfo_hz_`, `last_cfo_` | mc_dpsk_waveform.cpp:81-85, 128; .hpp:166-168 | mc_dpsk_waveform.cpp:195, 247, 328-332 |
| S14 | src/psk/multi_carrier_dpsk_demodulator.hpp:498, 501 | store | `cfo_hz_`, `corr_cfo_hz_` | .hpp:109, 123-127, 133-134; multi_carrier_dpsk.cpp:1570 | multi_carrier_dpsk.cpp:457-466, 1500, 1613, 1671-1695 |
| S15 | src/waveform/tone_burst_ack/tone_burst_detector.hpp:130-133, 206 | store | `freq_prior_hz_`, `freq_halfwidth_hz_` | via tone_burst_ack_monitor.hpp:153-154 | tone_burst_detector.cpp:434-440 |
| S16 | src/sync/sync_controller.hpp:39 | store | `position_gate_cfo` | sync_controller.cpp:223 | sync_controller.cpp:668 |
| S17 | src/gui/modem/monitor_station.cpp:581, 867, 892-914 | snapshot | per-direction `SessionCfoState` checkpoint/restore (whole tracker + peer_cfo) | :867, :900 | :902 (`restoreSessionCfoState`, modem_engine.cpp:1260-1270) |
| S18 | streaming_decoder.hpp:112, 156; monitor_seed_book.hpp:46; monitor_station.hpp:75 | telemetry | `DecodeResult.cfo_hz`, `lts_residual_cfo_hz`, seed-book and report copies | streaming_mcdpsk_decode.cpp:436; streaming_ofdm_decode.cpp:1506, 3367 | peer_cfo_hz_ (S9), monitor_window.cpp:355, tnc_monitor.cpp:117 |

**Trackers / policy (T)**

| # | file:line | what |
|---|---|---|
| T1 | src/sync/cfo_tracker.cpp:15-31, 37-86, 92-108, 114-155; cfo_tracker.hpp:113-164, 331-339, 381-394 | clamp reference (median of >= 3 chirps when uncertified), chirp seed, connected-anchor seed, pilot ingest + store, burst outcome (certify / rollback / session reference / 0 Hz), CFO-step confirmation, chirp median |
| T2 | src/sync/signal_policy.hpp:387-415, 435-448, 458-475 | `limitConnectedCFODrift` (1.0 Hz, corr 0.85), `connectedAnchorCFOSeed`, `combinePilotCFO` (2.0 Hz) |
| T3 | src/ofdm/lts_cfo_update.hpp:108-114, 124-166, 185-253 | t threshold, residual sigma, uncertified prior sigma, gain, phantom bound, `frameCorrection`, `stepHypothesisHz` |
| T4 | src/ofdm/cpe_cfo.hpp:45-71 | `significant`, `certifies`, `confirms` |
| T5 | src/gui/modem/streaming_sync_acquisition.cpp:1449-1502, 1332-1367 | sync-commit arbitration (measured vs chirp, trusted-chirp vote, seed, diag override, provisional vs established store) |
| T6 | src/gui/modem/streaming_ofdm_decode.cpp:1165-1195, 2213-2232, 2138-2156 | control-frame certify (adds CPE), data-frame feedback, burst first-frame feedback |
| T7 | streaming_ofdm_decode.cpp:2628-2670 | `undoFailedFrameCfoWalk`, `adoptCrcProvenCfoStep` |
| T8 | src/waveform/ofdm_chirp_waveform.cpp:291-317; chooser streaming_ofdm_decode.cpp:281-296 | LTS prior: certified (0), uncertified (CP/(2 kappa sqrt 3)), uninformed (1/(2T sqrt 3), monitor) |

**Bounds and constants (B)**

| # | file:line | value | users |
|---|---|---|---|
| B1 | src/sync/cfo_acquisition.hpp:22-31 | acquisition range 100 Hz wide / 50 Hz narrow | chirp_sync.hpp:289-293; streaming_frame_policy.hpp:39-42; multi_carrier_dpsk.cpp:262; tone_burst_constants.hpp:116; streaming_sync_acquisition.cpp:35-45, 947-948 |
| B2 | src/sync/signal_policy.hpp:51-61 | chirp phantom = tau_design(2 ms) x rate / 2 | streaming_sync_acquisition.cpp:47-59 -> cfo_tracker.cpp:48, 124; streaming_decoder.cpp:77-81 |
| B2' | src/ofdm/lts_cfo_update.hpp:136-166 | LTS phantom = sqrt(3) x CP/(2 kappa sqrt 3) = CP/(2 kappa) | ofdm_chirp_waveform.cpp:299-302 -> channel_equalizer_lts.cpp:475-476 |
| B3 | chirp_sync.hpp:263-265; lts_cfo_update.hpp:138-142; signal_policy.hpp:54-58; sync_controller.hpp:178-180 | kappa = fs / chirp rate, computed 3x, hard-coded 10 once | see D9 |
| B4 | src/sync/signal_policy.hpp:36-42 | chirp drift 1.0 Hz, pilot drift 2.0 Hz, trust corr 0.85 (labelled PROTOTYPE) | T1, T2 |
| B5 | ofdm_chirp_waveform.cpp:305-317 vs 1307-1311 | LTS pair unambiguous +-1/(2T) (21.4 Hz) vs marker-limited +-fs/(4L) (10.7 Hz) | monitor prior; E2/E3 |

**Phase accumulation / wrap (W)**: ofdm_chirp_waveform.cpp:1347-1352 (`cfoPhaseAtSample`, double, floor);
channel_equalizer_baseband.cpp:25, 39-50 (float per-sample wrap); multi_carrier_dpsk.cpp:457-466, 1500, 1613,
1671-1695 and multi_carrier_dpsk_demodulator.hpp:469-479 (double fmod); ofdm_chirp_waveform.cpp:794-801, 1083-1087,
1303-1305 (detector derotation); ping_gap_spectral.hpp:188, 214, 389 (per-carrier mix at f + cfo).

**TX-side injection (simulation only)**: chirp_sync.hpp:70-87; ofdm/modulator.cpp:47-52; multi_carrier_dpsk_config.hpp:54, 118;
waveform_factory.cpp:80; ota_channel_core/channel.cpp:34, 168-203. Out of the receive data flow.

**Data flow**
- E1 (chirp) -> `noteTrustedChirp` (median pool, corr >= 0.85) -> `seedFromChirp` / `seedFromChirpConnectedAnchor` (clamp vs `clampReference`) -> `sync_cfo_` (S2) -> `CFOTracker::store` or `storeProvisional` (S1).
- E2/E3 `measured_cfo_hz` replaces the chirp value only while S1 is not established (streaming_sync_acquisition.cpp:1470-1475).
- S2 -> `waveform_->setFrequencyOffset` -> S11 `cfo_hz_` -> S12 `freq_offset_hz` (NCO) -> E4 corrects S12 in-frame -> S11 `cfo_hz_`/`last_cfo_` = S12 -> `estimatedCFO()` -> `ingestPilotCfo` -> S1 (+ S2 or S4).
- E5 (CPE) -> certificate (T4) for control frames only; added to the feedback only for control frames.
- MC-DPSK: S2 -> S13 -> S14 (`setChirpDetected`); E7 discarded; E8 in-frame only; nothing returns to S1 except the chirp.
- Handshake: decoded frame `cfo_hz` (= S2) -> S9 `peer_cfo_hz_` -> `setKnownCFO` -> S1 `store` + `setSessionReference` (primary decoder at setConnected; listener when dual-listen configures it).
- Tone CONNECT_ACK E9 -> S10 -> `setToneAckHandshakePrior` -> S8 -> S15 (prior for later tone ACKs). Data tone ACKs: S1 (tracked, certified?) -> S15; an ACK beyond the bound -> S8 `tone_ack_offset_hz_` -> S15.
- Monitor: S17 snapshots/restores S1 x2 + S9 per heard sender.

### Disagreements
- **D1 Two phantom bounds for one quantity.** signal_policy.hpp:51-61 uses tau_design x rate / 2 (wideband 4.8 Hz, 500 Hz OFDM chirp 1.0 Hz, narrowband MC-DPSK 1 s sweep 0.5 Hz; streaming_decoder.hpp:527-529) vs lts_cfo_update.hpp:136-166 CP/(2 kappa) (wideband 4.8 Hz, 500 Hz 2.0 Hz; its own comment :82-83). They agree only on wideband because CP 96 = 2 ms. On 500 Hz the tracker treats a 1.0-2.0 Hz chirp jump as a CFO step needing a second chirp (cfo_tracker.cpp:48-76), while the LTS stage corrects the same offset as a phantom.
- **D2 Tone ACK uses the wideband bound in every band.** streaming_decoder.cpp:77-81 builds a default `ChirpConfig` (300-2700 Hz, 500 ms) = 4.8 Hz, used at :216-218, :468, :485-486; the sync path uses the session waveform's chirp (streaming_sync_acquisition.cpp:47-59). In a 500 Hz session the tone prior half-width is 4.8 Hz where the chirp's bound is 1.0 Hz.
- **D3 Tone ACK acquisition +-100 Hz in every band** (tone_burst_constants.hpp:116; streaming_decoder.cpp:465, 499-500; modem_engine.cpp:861) vs 50 Hz for the narrowband chirp (cfo_acquisition.hpp:23; enforced streaming_sync_acquisition.cpp:947-948, chirp_sync.hpp:289-290).
- **D4 Two definitions of the tone-ACK half-width.** modem_engine.cpp:874-876 stores 0.5 x step; streaming_decoder.cpp:219-226 stores 1 x step under the same name and a comment saying "to within half a hypothesis step".
- **D5 Feedback clamp vs in-frame correction.** The LTS stage may move the NCO by up to the 4.8 Hz phantom bound (channel_equalizer_lts.cpp:475-492), but feedback is clamped to 2.0 Hz (`combinePilotCFO`, signal_policy.hpp:37, 458-475). The clamp policy also depends on the frame kind: burst members always (streaming_burst_interleave.cpp:606, 914, 1109; streaming_ofdm_decode.cpp:2153-2154), lone data frames only when connected (:2216, :2536), control frames never (:1175-1176).
- **D6 What is fed back depends on the frame kind.** Control frames feed `estimatedCFO()` plus a significant CPE residual (streaming_ofdm_decode.cpp:1167-1173). Data and burst frames feed `estimatedCFO()` only (:2151, :2215; streaming_burst_interleave.cpp:605, 913), so their CPE measurement never corrects the tracker.
- **D7 Drift-clamp reference differs.** Burst first frame: `tracked()` (streaming_ofdm_decode.cpp:2152). Members: `burst_cfo_` (streaming_burst_interleave.cpp:914). Late join: `tracked_cfo` (:606). Step re-demod: `step_cfo_hz` (:1109). `burst_cfo_` is a second copy of `tracked()`.
- **D8 Three movement bounds, none derived from another:** chirp drift 1.0 Hz and pilot drift 2.0 Hz (signal_policy.hpp:36-37) vs phantom 4.8 Hz (:51-61). The 0.85 trust correlation is labelled PROTOTYPE (:41).
- **D9 Hard-coded kappa.** sync_controller.hpp:178-180 `kChirpCfoPeakLeadSamples = 10 * 100` (wideband kappa x wideband range) is applied to every connected chirp search (sync_controller.cpp:577-579). The 500 Hz OFDM chirp has kappa = 48, so the 1000-sample lead covers only 20.8 Hz of its 50 Hz range. The chirp down-search margins (+1000, +10000 samples; chirp_sync.hpp:229-236) are not derived either.
- **D10 The LTS-pair CFO formula exists three times** (ofdm_chirp_waveform.cpp:925-927, 1313-1315; channel_equalizer_lts.cpp:432-453) with different valid ranges: +-fs/(4L) for the detectors, +-1/(2T) for the demod. The monitor's uninformed prior (ofdm_chirp_waveform.cpp:305-317) assumes +-1/(2T) = +-21.4 Hz, while the warm detector's marker decision assumes a quarter turn (10.7 Hz).
- **D11 MC-DPSK has three CFO notions per frame.** The chirp value is used; the training residual is computed, clamped, then discarded (multi_carrier_dpsk.cpp:257-262 vs 1585-1589); the clock-track dial term is applied in-frame only (:1061). No in-frame measurement reaches the tracker (comment streaming_ofdm_decode.cpp:2210-2211), unlike OFDM.
- **D12 The session reference has 4+ copies that diverge.** `session_reference_cfo_` plus the chirp median (cfo_tracker.hpp:173-202), `peer_cfo_hz_` (modem_engine.hpp:863), and two trackers. setConnected seeds only the primary (modem_mode.cpp:291; `RxDecoderPair::operator->` = primary, rx_decoder_pair.hpp:33); the listener is seeded when configured (modem_dual_listen.cpp:387-388). The two trackers then run independently on the same link.
- **D13 Stale claims.** streaming_decoder.hpp:348-351 says the tone CONNECT_ACK prior is "from the PONG's dual chirp" and that the tracker "never" holds a value before the session. In fact the prior is set from the tone CONNECT_ACK's own reading (modem_engine.cpp:849-854, 874), and the tracker is stored at every sync commit (streaming_sync_acquisition.cpp:1363-1367). modem_protocol_binding.hpp:291-293 says the engine "takes the session's CFO reference from the PONG"; modem_engine.cpp:868-872 says it "seeds no session CFO".
- **D14 One |cfo| magnitude sentinel decides an estimator:** ofdm_stream_processor.cpp:406 (`|freq_offset_hz| < 0.1` gates E6). The others are numerical shortcuts (channel_equalizer_baseband.cpp:29, 41; multi_carrier_dpsk.cpp:458, 1671; ofdm_chirp_waveform.cpp:795).

### Proposed single home
`src/sync/link_cfo.hpp/.cpp`: the CFO of one receive path (receiver x sender). It owns geometry-derived bounds, the reading type, and all state. Waveforms and demodulators report readings and hold only the NCO value they were handed for the current frame.
```cpp
namespace ultra::cfo {
struct ChirpGeometry { float f_start, f_end, duration_ms, fs; int cp_samples; };
float kappaSamplesPerHz(const ChirpGeometry&);      // fs / rate - the only copy
float phantomBoundHz(const ChirpGeometry&);         // ONE formula (choose tau_design or CP; D1)
float acquisitionRangeHz(const ChirpGeometry&);     // 100 / 50
struct Reading { enum Src { Chirp, LtsPair, Cpe, Tone } src; float hz, sigma_hz; double evidence; bool valid; };
Reading ltsPairReading(std::span<const cf> h0, std::span<const cf> h1, double symbol_s); // E2/E3/E4 share it
class LinkCfo {
 public:
  explicit LinkCfo(ChirpGeometry);
  float demodHz() const;            // what the next frame's NCO runs at
  float priorSigmaHz() const;       // 0 certified / phantom / uninformed
  Reading tonePrior() const;        // centre + half-width for the tone ACK detector
  void onChirp(Reading); void onFrame(Reading lts, Reading cpe, bool crc_ok);
  void onGroupOutcome(int ok, int n); void onTone(Reading, bool crc_ok);
  struct State; State snapshot() const; void restore(const State&); void reset();
};
}
```
- **Callers:** StreamingDecoder (sync commit T5, frame feedback T6/T7, burst outcome T1), ModemEngine (session start, tone CONNECT_ACK), ToneBurstDetector (prior from `tonePrior()`), MonitorStation (one LinkCfo per heard sender instead of S17 checkpoint/restore), OFDMChirpWaveform/MCDPSKWaveform (receive `demodHz()`, return Readings), SyncController (lead = kappa x range).
- **Deleted:** S2-S6, S8-S10 (`sync_cfo_`, `burst_cfo_`, `mc_burst_cfo_`, `peer_cfo_hz_`/known, `reverse_tone_cfo_hz_`, `tone_ack_offset_hz_`, `tone_ack_handshake_prior_hz_`, the pending CONNECT copy); S11/S13 `last_cfo_` caches; `toneAckChirpPhantomBoundHz`; one of `chirpMultipathPhantomBoundHz` / `uncertifiedPriorSigmaHz`; `kChirpCfoPeakLeadSamples`; E6 (`estimateCFOFromTraining`) and E7 (MC-DPSK training CFO); the duplicated LTS-pair arithmetic in E2/E3. `CFOTracker` and the signal_policy/lts_cfo/cpe_cfo functions become private parts of LinkCfo.

### Not verified
- That the 500 Hz D1 mismatch (1.0 vs 2.0 Hz) or D9 (lead < kappa x range for 500 Hz) ever fires on a real session; both are from reading the code, not from measurement.
- Whether the PONG's chirp reaches the tone CONNECT_ACK prior through the tracker (S1 established at the PONG's sync), as the stale comment implies, or is reset before the wait. `reset()` paths (streaming_decoder.cpp:1868) were not traced to the call sites.
- `pending_step_cfo_` (cfo_tracker.hpp:439) has no age: a reading held minutes ago can confirm a step. Whether any path clears it except a later reading or `reset()` was not checked.
- E8's effect on the soft bits when the chirp CFO is wrong (the in-frame dial term absorbs it?) was not measured.
- B2 (ofdm_chirp_waveform.cpp float wrap, plan item B2): at land-d, `cfoPhaseAtSample` uses double + floor (:1347-1352), so no loop exists; the line the plan cites may refer to an older tree.

---

## 4. The 50-2950 Hz in-band filter (and the band plans around it)

Source: land-d @ 68bc2147. Paths relative to its root. Every file:line below was read with grep -n / sed -n.

Count: **27 sites in the 50-2950 Hz family** (rows 1-27: 8 definitions/duplicates, 15 local builders or runners, 4 consumers of the noise bandwidth B). The plan's "10 or more" holds. **12 more sites build or assume a different band or a nominal B** (rows 28-39). **5 rows cover the signal band plans** (rows 40-44, the second family: chirp, 500 Hz, tone ACK). Tests: 25 more `FIRFilter::bandpass(` / `2950` hits in 12 test files, not tabled.

### Sites

| # | file:line | what | edges/params | units | purpose | callers |
|---|---|---|---|---|---|---|
| 1 | include/ultra/dsp.hpp:38-47 | `kInBandFirTaps=101`, `kInBandLowHz=50`, `kInBandHighHz=2950`, `inBandNoiseBandwidthHz()` decl | 50-2950, 101 taps, Blackman | Hz | THE convention (its comment says so) | used only by filters.cpp:49. **Every builder below types the literals instead.** |
| 2 | src/dsp/filters.cpp:44-59 | `inBandNoiseBandwidthHz(fs)`: B = Σh²·fs/2, computed once per thread and cached | 2606.1 Hz at 48 kHz | Hz | converts Es/N0 to in-band SNR | rows 25 (MC-DPSK) |
| 3 | src/dsp/filters.cpp:61-79 | `FIRFilter::bandpass(taps, lo, hi, fs)`: windowed sinc, Blackman, coefficients **not normalized** | generic | — | the FIR every row 9-23 builds | rows 9-20, 23 |
| 4 | include/ultra/tx_burst_normalization.hpp:43-53 | `kReferenceBandFirTaps=101`, `kReferenceBandLowHz=50`, `kReferenceBandHighHz=2950`, `kReferenceSampleRateHz=48000` (**duplicates row 1**); its comment says "Power-normalized … unit-RMS tone remains unit-RMS" | 50-2950/101 | Hz | the simulator's copy of the reference band | rows 5, 21 |
| 5 | src/sim/tx_burst_normalization.cpp:59-79, 124-127 | `makeReferenceBandFirCoefficients()`: the **same formula as row 3, re-implemented** with float `kPi` (row 3 uses `M_PI`), cached static | 50-2950/101 Blackman | — | sim TX in-band RMS (`measureTxBurstInBandRms`, :148) | row 6, papr_reduction.cpp:108 |
| 6 | src/ota_channel_core/models.cpp:244-247 | `modemBandpassFirCoefficients()` returns row 5's coefficients | = row 5 | — | OTASim noise convention | models.cpp:132, tools/lowsnr_floor.cpp:94 |
| 7 | src/ota_channel_core/ota_channel_core/models.hpp:19-26 | literals `kModemReferenceBroadbandRms=0.3180724`, `kModemReferenceInBandRms=0.30482664`, `kModemInBandNoisePowerFraction=0.10858718` (= B/24000), `kModemBroadbandToInBandSnrOffsetDb=9.64221445` | results of the FIR, typed in | linear / dB | SNR dial → noise σ | models.cpp:251, row 8 |
| 8 | src/sim/channel_calibration.hpp:12-41 | aliases of row 7, plus `broadbandToInBandSnrDb` / `inBandToBroadbandSnrDb` (±9.642 dB) | — | dB | sim calibration | row 26 (the PHY reads it) |
| 9 | src/psk/multi_carrier_dpsk.cpp:1511-1525 | `updateDataSpanPhysicalSNR`: FIR built inline, primed on 101 samples | literals 50/2950/101, `config_.sample_rate` | power | MC-DPSK physical SNR (data span) | demodulateDataOnly :1505 |
| 10 | src/psk/multi_carrier_dpsk.cpp:1660,1662,1664 | `updateTrainingSNREstimate`: **three** FIRs (signal, residual, rx), each built separately | literals, `config_.sample_rate` | power | training SNR + physical SNR | processGotChirp |
| 11 | src/gui/modem/streaming_mcdpsk_decode.cpp:195 | `mcDpskFirstFrameLostWithData`: window power, primed on 100 samples | literals, **48000.0f literal** | power | "frame carried data" loss evidence | decodeMCDPSK path |
| 12 | src/gui/modem/streaming_mcdpsk_decode.cpp:212 | the same function, a second FIR over the frame span | literals, 48000 | power | `mc_lost_first_frame_strong_` (≥ kLostFirstFrameStrongSnr) | same |
| 13 | src/gui/modem/streaming_mcdpsk_decode.cpp:489 | `mcDpskMfskLookaheadWanted` (copy-paste of row 11) | literals, 48000 | power | M-FSK lookahead gate | MC-DPSK first frame |
| 14 | src/gui/modem/streaming_mcdpsk_decode.cpp:1060 | `continueMCDPSKCompactBurst`: tail window power, primed 100 | literals, 48000 | power | end of compact burst | continuation |
| 15 | src/gui/modem/streaming_sync_acquisition.cpp:1117-1118 | `measureBurstNoiseReference`: inter-chirp gap, primed glen/5 | literals, 48000 | rms | **the burst noise reference** (`sync_noise_ref_rms_`) | acceptDetectedSync |
| 16 | src/gui/modem/streaming_sync_acquisition.cpp:1189-1190 | `noteChirpSpanPowerSample`: chirp span, primed clen/10 | literals, 48000 | power | chirp in-band power sample | same |
| 17 | src/gui/modem/streaming_sync_acquisition.cpp:1241-1242 | the same function: training span, primed training_len/10 | literals, 48000 | power | training-span power | same |
| 18 | src/gui/modem/ping_gap_spectral.hpp:441-455 | `inBandSubSlotPowers`: primed on 101 samples | literals, `fs` param | power | PING-gap broadband guard | ping gap verdict |
| 19 | src/gui/modem/idle_noise_snr_estimator.hpp:18-25, .cpp:24-33 | its own `Config{band_low_hz=50, band_high_hz=2950, filter_taps=101}`, its own ENBW = 0.5·fs·Σh² (**re-derives row 2**) | config defaults = row 1 | Hz | idle in-band SNR meter | ModemEngine |
| 20 | src/gui/modem/modem_engine.cpp:151-172; modem_types.hpp:71-80; widgets/settings.hpp:74-77 | TX filter `tx_filter_`: centre 1500 ± bw 2900/2 = 50-2950, 101 taps, **disabled by default**; clamp `low ≥ 50`, `high ≤ fs/2−50` (literal) | 50-2950 (operator setting) | Hz | TX shaping | ModemEngine TX (modem_engine.cpp:999-1001); defaults typed twice (modem_types + settings) |
| 21 | src/sim/papr_reduction.cpp:107-127 (FIR, ×3 passes) and :129-170 (`idealReferenceBandLimit`, **FFT brick wall** 50-2950) | two filters under the "reference band" name | FIR Blackman vs brick wall | — | TX PAPR reduction (`applyPaprReduction`) | streaming_encoder.cpp:114-140. Runs only for non-coherent OFDM (:126 returns early for coherent): **probably unreachable** (not verified) |
| 22 | src/ota_channel_core/models.cpp:127-140 | `measureLoopInBandPower` (row 6 + own runner) | = row 5 | power | REAL_HF_LOOP channel level | channel model |
| 23 | tools/fading_index_sweep.cpp:149 | local FIR | literals, kFs | — | tool TX chain | tool |
| 24 | tools/lowsnr_floor.cpp:93-100 | row 6's coefficients + its own convolution loop | = row 5 | — | tool noise | tool |
| 25 | src/psk/multi_carrier_dpsk.cpp:841, 1857, 2040, 2044; streaming_mcdpsk_decode.cpp:233, 506, 811, 822, 1071 | consumers of `inBandNoiseBandwidthHz()` (B = 2606.1) | — | Hz | Es/N0 ↔ in-band, `inBandPowerReadsAsNoise` | — |
| 26 | src/ofdm/channel_equalizer_lts.cpp:126-133 | OFDM SNR: per-carrier → broadband (+10log10(2·Nc/N)) → `sim::broadbandToInBandSnrDb` (row 8, +9.642 dB literal) | — | dB | OFDM in-band SNR | LTS estimator |
| 27 | src/ota_channel_core/models.cpp:107; src/sim/tx_burst_normalization.cpp:82; src/sim/papr_reduction.cpp:87 | **three copies** of `processFirSample` (circular FIR runner); the fourth is `FIRFilter::process` filters.cpp:82 | — | — | run rows 5-6 | rows 5, 21, 22 |
| 28 | src/audio/spectral_carrier_sense.hpp:71-72; .cpp:210-211 | carrier-sense bin mask `ceil(200/bin)…floor(2900/bin)+1` at 23.4375 Hz bins | **200-2900** | bins | carrier sense (band test) | ModemEngine, MonitorRunner |
| 29 | src/gui/modem/modem_engine.cpp:536-537, 728; tools/peak_control_measure.cpp:237, 286; tools/lowsnr_floor.cpp:313 | `peak_control::apply(..., 250, 2750)`: FFT mask (peak_control.cpp:33-39) | **250-2750** literal | Hz | MC-DPSK TX clip-and-filter | guarded by geometry 8×1024, 500-2500 Hz (modem_engine.cpp:532-534, 717-720) |
| 30 | src/gui/modem/modem_engine.cpp:753-756; tools/fading_index_sweep.cpp:157-159 | OFDM peak-control band **derived**: first/last carrier ± 3 bins (`carrierFrequencyHzForLogical`); re-derived in the tool | ~0-3047 wideband | Hz | OFDM TX clip-and-filter | applyOfdmPeakControl |
| 31 | src/ofdm/peak_control.cpp:65-72 | `mcDpskToneBandThresholdDb`: `10·log10(3000/tone_bw)` | **B = 3000 Hz** nominal | dB | picks the MC-DPSK clip headroom | modem_engine.cpp:726, peak_control.cpp:109 |
| 32 | src/ota_channel_core/models.cpp:1336-1357; models.hpp:258-292 | `RxBandpassChannelModel`: Blackman sinc, **2047 taps**, double, edges from `--rx-filter` | configurable (e.g. 1250-1750) | Hz | sim receiver IF filter | wrapReceiverStages :1406 |
| 33 | src/ota_channel_core/models.cpp:32 (used :506, :961, :1288) | `kWattersonAnalyticLowpassHz = 3050`, Hilbert lowpass `min(3050, 0.45 fs)` | **3050** | Hz | sim analytic signal (Watterson, CFO shift, PA envelope) | channel models |
| 34 | src/gui/app.cpp:1010; src/gui/widgets/waterfall.hpp:75; tools/waterfall_viewer.cpp:371-372 | waterfall range | 0-3000 (GUI), 200-3000 (viewer) | Hz | display | — |
| 35 | tools/measure_analog_path.py:53 | multitone band | 300-2900 | Hz | analog-path SNDR | tool |
| 36 | tools/radio_passband.py:195-196 | probe noise band | 50-3800 | Hz | passband probe | tool |
| 37 | src/dsp/filters.cpp:21-42 | `FIRFilter::lowpass`: **Hamming**, DC-normalized (bandpass is Blackman, unnormalized) | generic | — | — | (no in-band caller found) |
| 38 | spectral_carrier_sense.hpp:10; ping_gap_spectral.hpp:97; modem_types.hpp:75 | comments that derive with **B = 2900** ("~19 dB", "2BT ~ 29") | 2900 | Hz | — | — |
| 39 | tools/mfsk_proto.cpp:168-170 | Es/N0 theory with `3000` | 3000 | Hz | tool | — |
| 40 | include/ultra/types.hpp:239-240; src/psk/multi_carrier_dpsk_config.hpp:49-50; src/gui/modem/modem_engine.cpp:42-43; src/sync/chirp_sync.hpp:34-35; src/sync/signal_policy.hpp:60-61; tools/mcdpsk_seed_junk.cpp:109-110; tools/otasim_audio_demo.cpp:43-44 | wideband chirp band, typed **5 times in production** | 300-2700 | Hz | sync, phantom bound | — |
| 41 | include/ultra/types.hpp:345-346; src/psk/multi_carrier_dpsk_config.hpp:193-194; tools/sc_narrow_bench.cpp:760-761; tools/gui_qso_scenario.sh:147,395; tools/replay_corpus.sh:63-66; tools/ota_simulator.cpp:91,242 | 500 Hz chirp / IF filter | 1250-1750 | Hz | narrowband | — |
| 42 | src/psk/multi_carrier_dpsk_config.hpp:184-191 | narrowband MC-DPSK carriers derived (1500 ± 1.5·3·fs/1024) | 1289-1711 | Hz | 500 Hz handshake | — |
| 43 | src/waveform/tone_burst_ack/tone_burst_constants.hpp:59-60, 65-69, 84-89, 102 | tone-ACK subband 2400-2700, diversity −1325 Hz, 500 Hz shift −1025 Hz (→ 1375-1600) | literal | Hz | tone ACK | — |
| 44 | tools/radio_passband.py:43-50 | re-derives the 59 and 21 OFDM tones (1265.6-1757.8) in Python | — | Hz | tool | — |

### Disagreements

- **Nominal 3000 Hz against the measured 2606.1 Hz.** peak_control.cpp:71 uses `10·log10(3000/tone_bw)`. dsp.hpp:38-47 says B = 2606.1 Hz, and that using 2900 already reads 0.46 dB off. So `mcDpskToneBandThresholdDb` is 10·log10(3000/2606.1) = **+0.61 dB** off the convention. It picks the MC-DPSK clip headroom (modem_engine.cpp:724-728).
- **The carrier-sense band misses OFDM carriers.** spectral_carrier_sense.hpp:71-72 uses 200-2900 Hz and its comment claims "every waveform's energy lies in 200-2900 Hz". Wideband OFDM occupies 140.6-2906.25 Hz (pilot_pattern contract, k = −29..30 × 46.875 Hz). With bin_hi = floor(2900/23.4375)+1 (.cpp:211), the band test drops the carriers at 140.6, 187.5 and 2906.25 Hz: **3 of 59**.
- **Two implementations of one FIR.** filters.cpp:61-79 (`M_PI`) and tx_burst_normalization.cpp:59-79 (float `kPi`) are the same formula, written twice. Bit-identity is not verified. The constants are also duplicated: dsp.hpp:44-46 and tx_burst_normalization.hpp:50-52. The receiver measures with row 3 and the simulator calibrates with row 5.
- **One B, three routes.** MC-DPSK converts with `inBandNoiseBandwidthHz()` (computed at runtime, filters.cpp:44-59). OFDM converts with `sim::broadbandToInBandSnrDb` (channel_equalizer_lts.cpp:130-131). That function adds the typed-in **9.64221445 dB** (models.hpp:26), so the PHY depends on a simulator header. The idle meter computes its own ENBW (idle_noise_snr_estimator.cpp:32). All three agree today (0.10858718 × 24000 = 2606.09 Hz). Only the tests tie them (test_channel_noise_contract.cpp, test_mcdpsk_noise_bins.cpp; which assertion pins which is not verified).
- **Hard-coded rate against the configured rate.** 7 decoder sites pass `48000.0f` (streaming_mcdpsk_decode.cpp:195, 212, 489, 1060; streaming_sync_acquisition.cpp:1118, 1190, 1242), and `inBandNoiseBandwidthHz()` takes its default 48 kHz at streaming_mcdpsk_decode.cpp:233, 506. The PSK sites use `config_.sample_rate` (multi_carrier_dpsk.cpp:1515, 1660). The estimators disagree on any rate other than 48 kHz.
- **The same "power of a span", primed differently at each site.**

  | Priming | Sites |
  |---|---|
  | 100 samples, one short of the 101-tap fill | streaming_mcdpsk_decode.cpp:196-197, 490-491, 1061 |
  | 101 samples | multi_carrier_dpsk.cpp:1516-1518, ping_gap_spectral.hpp:448-453 |
  | gap length / 5 | streaming_sync_acquisition.cpp:1112 |
  | length / 10 | streaming_sync_acquisition.cpp:1192, 1238 |
  | `coeffs.size()` | models.cpp:139 |

  Nine hand-written loops do one job. The numeric effect is small. The cost is the duplicated code.
- **Two filter shapes under one name.** papr_reduction.cpp:129-170 brick-walls 50-2950 Hz (noise bandwidth 2900 Hz). The FIR's Blackman skirts give 2606 Hz.
- **Two windows.** `FIRFilter::lowpass` uses Hamming and normalizes to DC gain 1 (filters.cpp:33-38). `bandpass` uses Blackman and does not normalize (filters.cpp:74-76). tx_burst_normalization.hpp:46 claims a "power-normalized convention", but no code normalizes.
- **The MC-DPSK peak-control band is a literal.** It is 250-2750 at modem_engine.cpp:536 and :728 and at 3 tool sites, valid only behind a 4-way geometry check (modem_engine.cpp:532-534, 717-720). The OFDM band is derived from the carriers (modem_engine.cpp:753-756), and tools/fading_index_sweep.cpp:157-159 copies that derivation.
- **The chirp band 300-2700 is typed in 5 production places.** types.hpp:239-240, multi_carrier_dpsk_config.hpp:49-50, modem_engine.cpp:42-43 (which overwrites the config), chirp_sync.hpp:34-35, signal_policy.hpp:61 (the phantom bound is a constexpr over the literals). Nothing ties them together.
- **The TX filter default is typed twice**, as 1500 ± 1450 in modem_types.hpp:73-76 and settings.hpp:74-77, plus a literal 50 Hz clamp at modem_engine.cpp:160-161.

### Proposed single home

`src/dsp/in_band.hpp` (namespace `ultra::in_band`). The convention lives in DSP. The simulator and every estimator read it, never the reverse.

```cpp
struct Band { float low_hz, high_hz; };
inline constexpr Band kReference{50.0f, 2950.0f}; inline constexpr size_t kTaps = 101;
const std::vector<float>& coefficients(double fs = 48000.0);     // the one FIR (Blackman), cached per fs
double noiseBandwidthHz(double fs = 48000.0);                     // Σh²·fs/2 = 2606.1 Hz
double broadbandToInBandDb(double fs = 48000.0);                  // 10·log10((fs/2)/B) = 9.642
double spanPower(std::span<const float> x, std::span<const float> prime = {}, double fs = 48000.0); // primed on kTaps
class Runner { /* the one streaming FIR runner (replaces 3x processFirSample) */ };
```

A sibling, `src/dsp/band_plan.hpp`, holds the signal band plans. All of them derive from the waveform configs.

```cpp
Band chirpBand(BandwidthMode);                 // 300-2700 | 1250-1750
Band ofdmOccupiedBand(const ModemConfig&);     // first/last carrier (carrierFrequencyHzForLogical)
Band toneAckBand(BandwidthMode, bool diversity);
Band carrierSenseBand();                       // union of every waveform's occupied band (fixes 200-2900)
Band peakControlBand(const ModemConfig&|MultiCarrierDPSKConfig&); // occupied ± 3 bins, one rule
```

- **Become callers of `spanPower` / `coefficients`:** rows 9-18, 22-24.
- **Become callers of `noiseBandwidthHz`:** rows 19 (the idle meter drops its Config band and ENBW), 25, 31 (3000 → B).
- **Becomes a caller of `broadbandToInBandDb`:** row 26 (the PHY stops including sim/channel_calibration.hpp).
- **Become callers of `band_plan`:** rows 28-30, 40-43.
- **Deleted:**
  - tx_burst_normalization.hpp:48-52 constants and tx_burst_normalization.cpp:59-79 (row 5 returns `in_band::coefficients(48000)`);
  - the three `processFirSample` copies (row 27);
  - the typed-in models.hpp:25-26 fraction and offset, replaced by a `static_assert` or a startup check against `noiseBandwidthHz`;
  - papr_reduction's brick wall (`idealReferenceBandLimit`), or it keeps the same `Band` and says it is a different shape;
  - the 7 literal `48000.0f`s.
- **Stay as they are:** the TX filter (operator setting; its default comes from `kReference`), the sim IF filter (row 32), the Hilbert band (row 33, an internal simulator stage) and the display ranges.

### Not verified

- Whether `FIRFilter::bandpass` and `makeReferenceBandFirCoefficients` are bit-identical (M_PI double→float vs float kPi).
- Whether `papr_reduction` (rows 21 and 27) is reachable in production. Every OFDM rung is coherent and streaming_encoder.cpp:126 returns early for coherent modulation, so it looks dead.
- Which CTest pins `kModemInBandNoisePowerFraction` against `inBandNoiseBandwidthHz` (candidates: tests/test_channel_noise_contract.cpp, tests/test_mcdpsk_noise_bins.cpp).
- Python tools other than those listed. tx_spectrum.py derives its band from the signal and was not tabled.

---


## 5. Timing formulas

Source: `land-d` at 68bc2147, read only. Paths are relative to the land-d root. Every file:line below was read with grep -n or sed -n.

**The claim "4 formulas" is low.** There are **5 independent frame-airtime models** (wideband long-CP, wideband wire, decoder slicing, narrowband, MC-DPSK) and **4 different ACK-deadline (RTO) formulas** (wideband logical scalar, wideband unified/physical, narrowband, MC-DPSK). On top of these sit about **25 derived deadlines** in `Connection` and the decoder, plus **7 frontend, simulator or tool copies**. The table lists **72 sites**.

### Worked example (all numbers computed from the constants, no code run)

**Wideband QPSK R1/2, cw 8, 5-frame burst**
- Data symbol: pilot spacing sp8, so 51 data carriers and 102 bits per symbol. 5184 bits need 51 data symbols, plus 2 LTS symbols = 53 symbols per frame.
- Control frame (QPSK R1/4, 1 codeword): pilot spacing sp5, so 94 bits per symbol and 9 symbols.

| Quantity | Model / site | Value |
|---|---|---|
| Data frame | long CP: 53 x 1152 samples (`wideOFDMFrameTiming`) | 1272 ms |
| Data frame | wire CP: 53 x 1120 samples (`wideOFDMWireFrameSamplesForCodewords`, decoder `minSamplesForCWCountExplicit`) | 1237 ms |
| Control frame / descriptor | long CP | 216 ms |
| Control frame / descriptor | wire | 210 ms |
| 5-frame burst | `wideOFDMBurstAirtimeMs`: 1200 + 5 x 1272 | 7560 ms |
| 5-frame burst | `unifiedBurstAckTimeoutMs` wire model: chirp + descriptor + 5 frames + 150/50 guards | 7794 ms |
| 5-frame burst | what the encoder actually sends on a warm chirpless group: descriptor + 5 frames + guards | 6594 ms |
| Sender RTO, per-round physical | `unifiedBurstAckTimeoutMs(5)`: 7794 + 5473 + 1400 + 216 + 1500 + 1200 | 17583 ms |
| Sender RTO, ARQ scalar | `computeWideOFDMAckTimeoutMs(window 8)`: 11376 + (216 + 11406) + 1400 | 24398 ms |
| Receiver group timeout | (N-1) x 1237 x 1.5 + 3000 | 10420 ms after first-member decode = 5473 ms after burst end |

The 2-frame case is different: the receiver's 8 s floor applies, so its timeout fires about 6763 ms after the burst ends. The sender's formula budgets 3618 ms for that step.

**MC-DPSK 16-FSK-F R1/4, cw 3, 1024 samples per symbol (ROBUST_MID)**
- Frame: 244 data symbols + 9 overhead symbols. `data_ms` = 5397, `data_only_ms` = 5205, `ack_ms` = 3648 (one v2 control codeword at 16-FSK).
- Window 3: 1200 + 192 + 3 x 5205 = 17007 ms ≤ 19000.
- RTO: 2 x 3 x 5397 + 3648 + hold 6397 + 3000 = **45427 ms**.

| Burst model | Site | Value |
|---|---|---|
| Wire burst | chirp + training/ref once + 3 x data-only | 17007 ms |
| RTO's burst term | 3 x `data_ms` | 16191 ms |
| `mcDpskBurstSpanMs` | span model | 26236 ms |
| `publishToneAckAirtimeCap` | burst term | 16191 ms |

**500 Hz QPSK R1/2, cw 8, 2-frame burst**
- Data frame: 146 symbols x 2240 samples = 6813 ms. Descriptor: 23 symbols = 1073 ms.
- Anchored burst: 1200 + 1073 + 2 x 6813 = 15899 ms.
- `computeNarrowOFDMAckTimeoutMs` = **23071 ms**.
- `publishToneAckAirtimeCap` prices the burst as 2 x 6813 = 13626 ms, so its slot is 5339 ms and it allows the 100 ms rung (3.4 s ACK). With the anchor and descriptor the timeout itself prices, the slot is 3066 ms, which only fits the 50 ms rung (1.7 s ACK).

### Sites

| # | file:line | formula / constant | inputs | airtime model / units | callers (file:line) |
|---|---|---|---|---|---|
| **A. Geometry constants restated in the protocol** ||||||
| 1 | src/protocol/connection_policy_timing.hpp:21 | `kOFDMSampleRate = 48000` | – | samples/s | everywhere below; restated at #64-#67 |
| 2 | connection_policy_timing.hpp:28-30 | `kWideOFDMSymbolSamples = 1024 + 128` (LONG CP) | – | 1152 samples = 24 ms. The wire uses 96 CP (`include/ultra/types.hpp:323`, `getCyclicPrefix` types.hpp:250-262) | `wideOFDMFrameTiming` #8, `wideOFDMStructureWindowMs` #12 |
| 3 | connection_policy_timing.hpp:35-37 | `kWideOFDMWireSymbolSamples = 1024 + 96` | – | 1120 samples = 23.33 ms | #7 |
| 4 | connection_policy_timing.hpp:39-45 | `kWideOFDMFullAnchorExtraSamples/Ms = 2x500 ms chirp + 2x100 ms gap` | – | 57600 samples / 1200 ms; restates `ChirpSync::getTotalSamples` (src/sync/chirp_sync.hpp:329-333) and the gap at src/waveform/ofdm_chirp_waveform.cpp:228 | #9 #10 #11 #19 #20 #27 #44 |
| 5 | connection_policy_timing.hpp:47, 54-55, 77-78 | `kNarrowOFDMSymbolSamples = 2240`; narrow anchor = 2x500 + 2x100 | – | 46.67 ms/symbol; 1200 ms (presets::narrowbandOFDM types.hpp:340, 352) | #14 #25 #35 |
| 6 | connection_policy_timing.hpp:83-93, 489-491 | `kMCDPSKDualChirpPreambleMs = 1200`; narrow 2200; `kMCDPSKInterFrameGuardMs = 100`; training 8 + reference 1 symbols | – | restates `MultiCarrierDPSKConfig` (src/psk/multi_carrier_dpsk_config.hpp:45, 51, 117, 195) and `MCDPSKWaveform::getMinSamplesForCWCount` (src/waveform/mc_dpsk_waveform.cpp:385-392) | #15 #16 #17 #36 #39 |
| **B. Frame / burst airtime models** ||||||
| 7 | connection_policy_timing.hpp:121-131, 134-142 | `wideOFDMSymbolsForCodewords` = 2 + ceil(cw·648/bps); `...WireFrameSamples` = symbols x 1120 | mod, rate (pilot spacing), cw | wire-exact samples | #10, connection_rate.cpp:1203-1205 (#27) |
| 8 | connection_policy_timing.hpp:178-201 | `wideOFDMFrameTiming(ForCodewords)`: `data_ms`, `ack_ms` = symbols x 24 ms | mod, rate, cw | **LONG CP 1152**. `ack_ms` = 1 codeword **at the data rung** | connection.cpp:1086, 1105; connection_arq.cpp:1081, 1083; monitor_station.cpp:185; #11 #13 #18 #21 #22 |
| 9 | connection_policy_timing.hpp:147-169 | `wideOFDMWireBurstSamples` = anchor + descriptor (N>1) + N x frame [+ second anchor] | mod, rate, N, cw, force | wire samples; **always prices the chirp** | #22 only |
| 10 | connection_policy_timing.hpp:229-245 | `wideOFDMBurstAirtimeMs` = N x data_ms(long CP) + 1200 | mod, rate, N, cw | long CP, **no descriptor, no lead/tail** | connection_arq.cpp:1086, 1196; connection_data.cpp:1458; #11 #19 |
| 11 | connection_policy_timing.hpp:254-275, 277-305 | `wideOFDMBurstFrameBudget` (frames whose `wideOFDMBurstAirtimeMs` + extra ≤ ceiling); ceiling 8600 base / 11500 escalated / env clamp 5000-12000 | mod, rate, cw, window, streak | key-down ceiling (PA duty) priced on #10 | connection_arq.cpp:1191, 1310; connection_rate.cpp:823, 871 |
| 12 | connection_policy_timing.hpp:209-216 | `wideOFDMStructureWindowMs` = (control frame + 1 symbol) x 1152 + 9600 + 1000 samples | – | restates `SyncController::structureSearchWindowSamples` (src/sync/sync_controller.hpp:175-176, 187-188) on long CP | connection_session.cpp:744 |
| 13 | connection_policy_timing.hpp:223-227 | `maxWideOFDMPhysicalTurnAfterAnchorTrainingMs` = 12000 + control `ack_ms` | – | 12216 ms | streaming_sync_acquisition.cpp:369-372 (provisional air gate) |
| 14 | connection_policy_timing.hpp:547-570 | `narrowOFDMFrameTiming`: data and `ack_ms` = (2 + ceil) x 2240 | mod, rate, cw | `ack_ms` = **control profile QPSK R1/4** (unlike #8) | connection.cpp:1090, 1109; connection_arq.cpp:1062, 1161; connection_data.cpp:1468; #35 |
| 15 | connection_policy_timing.hpp:478-509 | `mcDpskFrameTiming`: overhead 9 symbols, `data_only`, `data` (overhead + data), `ack` (overhead + 1 codeword) | mod, carriers, sps, cw | symbols x sps / 48 kHz | connection.cpp:1094, 1113; connection_arq.cpp:984; connection_data.cpp:1462; connection_follow.cpp:49, 52, 354, 454, 788; connection_session.cpp:765; connection_policy_rungs.hpp:303, 305; streaming_mcdpsk_decode.cpp:284, 877; monitor_station.cpp:202 |
| 16 | connection_policy_timing.hpp:512-521 | `mcDpskBurstAirtimeMs` = chirp + overhead + N x data_only | timing, N, chirp | **matches the encoder** (streaming_encoder.cpp:644-651: one preamble, then `modulate()` per frame) | #31 only |
| 17 | connection_policy_timing.hpp:528-540 | `handshakeControlFrameAirtimeMs` = #16(N=1) + 2 x 100 ms guard | mod, carriers, sps, narrow, cw | 5048 ms wideband CONNECT (2 codewords DBPSK 8/1024) | connection.cpp:1152; monitor_station.cpp:129 |
| 18 | connection_policy_timing.hpp:578-597 | `sessionDataRateBps` = payload / `data_ms` | mode, mod, rate, cw | long-CP frame (#8) | tools/ultra_tnc.cpp:914 |
| 19 | src/protocol/connection_rate.cpp:1179-1255 | `physicalDataRoundTiming`: per-frame header `total_cw` x wire frame + **anchor always** + descriptor + guards → `airtime_ms`, `ack_timeout_ms` | transmitted frames | wire samples; **a warm group's chirp is priced although not sent** | connection_arq.cpp:1357 (`finalizeUnifiedBurstWindow`), connection_rate.cpp:1284 (`noteDataBurstKeydown`) |
| 20 | src/protocol/connection_arq.cpp:1144-1209 | `latentRateCandidateGeometryFor`: narrow burst = anchor + control + N x data; wide burst = #10 (+anchor if forced); cycle = burst + `kMedianNonDataCycleMs` 1790 (literal at :1165 and :1202) [+ 1500 hold on narrow] | mod, rate | long CP; cycle time for the rate selector | latent/EVM selectors via `cycle_s` (latent_rate_controller.hpp:413-452, evm_rate_selector.hpp:464-515) |
| 21 | src/protocol/connection.cpp:1084-1130 | `currentDataFrameAirtimeMs` / `currentControlFrameAirtimeMs` / `currentBurstAnchorAirtimeMs` (fallbacks 1000 / 500 / 0) | session mode | wide control = #8(QPSK R1/4); narrow control = #14; **narrow anchor = 0**; MC-DPSK control = `ack_ms` at the **data** constellation | #45-#52 |
| **C. ACK deadlines (RTO) and ACK-side holds** ||||||
| 22 | connection_policy_arq.hpp:397-430 (+378-395) | `unifiedBurstAckTimeoutMs` = burst(#9 + guards) + (remaining/2 + 3000) + (max(700, frame/2) + 700) + control `ack_ms` + 1500 + 1200 | mod, rate, cw, N | wire; ACK priced as a 216 ms OFDM control frame | connection_arq.cpp:1327; connection_data.cpp:1479 |
| 23 | connection_policy_arq.hpp:331-357 | `computeWideOFDMAckTimeoutMs` = #10 + `ack_ms`(data rung) + max(sack, #10 + 30) + max(700, data/2) + 700, floor 8000 | mod, rate, window, sack, cw | long CP; **counts the burst twice** (`tx_burst` + `physical_sack_hold`) | connection_arq.cpp:1106 (ARQ scalar); connection_session.cpp:830, 909 (control retries, window 1); monitor_station.cpp:190 |
| 24 | connection_policy_arq.hpp:256-263, 265-267 | `wideOFDMSackDelayMs` = #10 + 30; tail delay 30 | – | – | #23 only (the comment at connection_arq.cpp:1324 claims #22 uses it; #22 does `(void)` it at :424) |
| 25 | connection_policy_arq.hpp:579-617 | `computeNarrowOFDMAckTimeoutMs` = (1200 + ctl + N x data) + 2 x ctl + 120 + max(700, data/2) + max(sack, 1500); clamp [4500, max(floor, 14000 + 1500 + 8000(N-1))] | mod, rate, cw, N, sack | always prices the anchor (chirpless steady bursts are shorter) | connection_arq.cpp:1064; monitor_station.cpp:176 |
| 26 | connection_policy_arq.hpp:503-520 | `computeMCDPSKAckTimeoutMs` = 2 x N x data_ms + ack_ms + hold + 3000, clamp [max(18000, rtt), max(72000, rtt)] | timing, N, hold | **N x data_ms, no chirp** (≠ #16); ACK = v2 control frame | connection_arq.cpp:1017, 1026 (table); connection_follow.cpp:792; connection_policy_rungs.hpp:311; monitor_station.cpp:204 |
| 27 | connection_policy_arq.hpp:526-528, 533 | `mcDpskPartialSackHoldMs` = max(1500, data_ms + 1000); `kToneBurstReceiverSackHoldMs = 1500` | timing | – | connection_arq.cpp:1015; connection_follow.cpp:359, 793; rungs.hpp:311; monitor_station.cpp:205; restated as the ARQ default `tone_burst_partial_sack_delay_ms_ = 1500` (src/protocol/selective_repeat_arq.hpp:620) |
| 28 | connection_arq.cpp:1093-1100 | wide SACK delay = data_ms + ack_ms + 30 (sliding); "physical hold" = #10 + 30 (logged only) | – | long CP | ARQ `setSackDelay` |
| 29 | connection_arq.cpp:36-40; selective_repeat_arq_policy.hpp:97-99 | ACK dedup basis = control airtime + 30 + 30; window clamp(basis + 40, 80, 500) | control airtime | ms | ARQ |
| 30 | selective_repeat_arq_policy.hpp:132-134 | hole-probe initial timer clamp(rto/2, 1200, 2500) | rto | ms | SelectiveRepeatARQ |
| 31 | connection_policy_arq.hpp:444-470, 472-481 | `mcDpskWindowSizeForTiming`: largest N ≤ 3 with #16 ≤ 19000; integer overload 19000 / data_ms (no chirp) | timing | uses #16 (wire); overload has no src caller found | connection_arq.cpp:989; connection_follow.cpp:55, 57, 467, 791; rungs.hpp:291, 307; streaming_mcdpsk_decode.cpp:283, 876; monitor_station.cpp:204 |
| 32 | src/protocol/selective_repeat_arq.cpp:2080-2091 | `ackTimeoutForFrames`: table entry, capped at the scalar | N | – | connection_session.cpp:673-675, 688-690, 732; connection_data.cpp:1480; connection_arq.cpp:713 |
| **D. Tone ACK airtime, ACK caps, listen-before-ACK** ||||||
| 33 | src/waveform/tone_burst_ack/tone_burst_constants.hpp:128-149, 411-414 | tone ACK = 34 symbols x {12, 25, 50, 100, 200} ms | SNR (staircase) | **408 / 850 / 1700 / 3400 / 6800 ms**; encoder `samples_per_symbol = 48000·ms/1000` (tone_burst_encoder.cpp:31) | station_core.cpp:340-356 |
| 34 | src/protocol/connection_data.cpp:1444-1500 | `publishToneAckAirtimeCap`: slot = rto − (burst + 700 + max(700, frame/2)); cap = slot/34 | mode, frames | wide burst = #10 (long CP, no descriptor), `frame_ms = burst/N` (includes the anchor share); **narrow burst = N x data (no anchor, no descriptor)**; MC-DPSK burst = N x data_ms; margin copied by hand ("as the timeout budgets") | `tone_ack_max_symbol_ms_` → station_core.cpp:347 |
| 35 | connection_policy_arq.hpp:80-91 | `toneAckSymbolMsCapSinceAnchor` = (rto − (150 + 1200 + since_anchor + 500)) / 34 | since_anchor, rto | prices the wideband anchor and the default lead-in | station_core.cpp:352 |
| 36 | connection_policy_arq.hpp:36, 45-56, 60-72 | `kAnchoredBackstopWindowMs = 12000 + 1410 + 1200` = 14610; `anchoredBackstopReconfirmFits` / `deferredToneAckCannotEndBeforeResend` = 150 + 1200 + window/since + ack + 500 ≤ rto | rto, ack ms | hard-coded 1410 = 1200 anchor + 210 descriptor | streaming_sync_acquisition.cpp:567-569; connection_arq.cpp:713-716 (ack = `kLongestAckMs` = 34 x 100 = 3400); station_core.cpp:499 |
| 37 | connection_policy_arq.hpp:27-28 | `kDescriptorLostReverseTxHoldMs = 12000 + 1000` | – | 13000 ms | station_core.cpp:384, 520 |
| 38 | connection_policy_arq.hpp:215-219 | `deferredToneAckBudgetMs` = min(**12000**, max(2500, samples/**48** + 500)) | samples remaining | literal 48 kHz and literal 12000 | station_core.cpp:392 (and `air_rem / 48` again at station_core.cpp:391) |
| 39 | connection_arq.cpp:30, 1415-1423 | tone-ACK monitor arm window = max(8000, rto) | rto | – | `on_arm_tone_burst_ack_monitor_` |
| **E. Handshake windows** ||||||
| 40 | connection_policy_arq.hpp:143-148 | `connectRetryIntervalMs` = 4 x A + 30 | A = #17 | 20222 ms wideband | connection_session.cpp:610-612 → connection_handlers.cpp:89 (+ jitter 0..interval/2), :383; connection_session.cpp:139, 155, 618; connection_data.cpp:657; connection.cpp:523, 538 |
| 41 | src/protocol/connection_session.cpp:138-143, 154-161 | parked-call answer window = interval − 3A; silence limit = 2.5 x interval + 30 + A | interval, A | – | parkInboundConnect |
| 42 | connection_session.cpp:386-387 | call-cancel answer wait = 3A − since keyed | A | – | DISCONNECT on cancel |
| 43 | connection_session.cpp:614-624 | responder fail-safe = max(2200, retries x interval + A) | – | – | handshake |
| 44 | src/gui/modem/monitor_station.cpp:127-132 | monitor CONNECT_ACK wait = 1.5 x #40 at the **default** `ConnectionConfig` DBPSK geometry | narrow flag | – | monitor_station.cpp:337 |
| **F. Session control-exchange deadlines (Connection)** ||||||
| 45 | connection_session.cpp:626-651 | `dataTurnAckGuardMs` = ctl/2 + 30 (floor 250); `dataTurnConnectGuardMs` = anchor + ctl + data/2 (floor 500); `dataTurnControlGuardMs` = anchor + ctl (floor 500) | #21 | narrow anchor = 0 (#21) | turn logic |
| 46 | connection_session.cpp:653-658 | `turnRequestHoldoffAfterDataMs` = 2 x controlGuard + data (floor 2000) | – | – | #47 #48 #50 |
| 47 | connection_session.cpp:694-731 | `turnRequestRetransmitMs` = max(2500, holdoff + ctl, 2 x (150 + guard + 50 + 2500), arq_rto(1) on non-wide) | – | `kDefault*` lead/tail and 2500 search window (= CHIRP_MAX_SEARCH, #60) | link_control_plan |
| 48 | connection_session.cpp:742-754 | `lightTurnRequestRetransmitMs` = lead + tail + ctl + 2 x structure window + release + lead + tail + guard + 2 x structure window | – | `configured*` lead/tail (env) | link_control_plan |
| 49 | connection_session.cpp:760-774 | `robustControlRoundTripMs` = 4 x (150 + 1200 + ack_ms + 50) + 3000 | mod | **hard-coded 8 carriers / 1024 sps** | robust round-trip seed |
| 50 | connection_session.cpp:776-798 | turn-request ACK-embedded retransmit; file-cancel guards (guard + 1-2 data frames, floors 1500) | – | – | turn/cancel |
| 51 | connection_session.cpp:800-860 | `modeChangeRetryMs` = max(2 x guard + 30, #23(control, window 1) or `arq_.getAckTimeout()`, min(Tc, 8000)) | – | wide: 8000 floor | MODE_CHANGE |
| 52 | connection_session.cpp:862-1021 | DISCONNECT: keydown = guard + guard samples (+ IDENT lead); retry = max(#23(window 1), round trip, Tc, 5000) wide, else max(round trip, #47, 5000); hard timeout (stretched off wide), grace, ACK repeat (floor 2000) | – | – | close state |
| 53 | connection_session.cpp:672-684, 686-692 | `peerSilentLinkLostMs` = min((retries + 1) x rto, max(4 x rto, 180000)); `peerStoppedFeedingMs` = rto + holdoff | rto (#32) | on wideband rto = **scalar #23**, not the per-round #22 | link liveness |
| 54 | src/protocol/connection_policy_follow.hpp:100-118, 120-138 | `followReturnCost` (rto_m/2 + w x frame + ack − rto_o/2); `followFallbackSmallWindowMs` (round = w x frame + ack + guards) | rto, frame, ack | MC-DPSK burst without chirp (≠ #16) | connection_follow.cpp:465-470, 794-795 (rto_o = `arq_.getAckTimeout()`, the scalar) |
| 55 | src/protocol/connection_follow.cpp:353-365 | `mcDpskBurstSpanMs` = w x data_ms + ack_ms + hold | timing | fourth MC-DPSK burst model | follow readings |
| 56 | src/protocol/connection_policy_rungs.hpp:298-318 | `mcDpskFirstProbeAfterCleanBursts`: failed = w x data + RTO(w); clean = w x data + ack | – | RTO already contains the burst (counted twice) | McDpskRateController |
| 57 | connection_policy_arq.hpp:305-328 (+288) | `retxTroughDeferMs` = clamp(Tc·2^(n−1) − elapsed, 0, min(T_cycle/2, 8000)) | Doppler, elapsed | – | connection_rate.cpp:1415 |
| **G. Receiver-side deadlines (decoder)** ||||||
| 58 | src/gui/modem/streaming_burst_interleave.cpp:390-399; streaming_decoder.hpp:2277 | `burstGroupTimeoutMs` = max(**8000**, (N−1) x block x 1.5 + 3000) from first-member decode; no-block fallback 8000 x N/4 | N, measured block | literal 48000.0f | streaming_burst_interleave.cpp:302-310 |
| 59 | streaming_burst_interleave.cpp:638-642, 652-667; streaming_mcdpsk_decode.cpp:945-948 | descriptor/late-join/MC-DPSK air end = start + N x measured block | measured | **the only measured air end** | `burstAirSamplesRemaining` → station_core.cpp:383 |
| 60 | src/gui/modem/streaming_sync_acquisition.cpp:30; streaming_decoder.hpp:2334 | `CHIRP_MAX_SEARCH = 120000` (2.5 s); `CHIRP_SAMPLES = 57600` (1.2 s) | – | restated as `kFullAnchorSearchWindowMs = 2500` (connection_policy_timing.hpp:172) | search, #47 |
| 61 | streaming_sync_acquisition.cpp:1658-1661; streaming_decoder.hpp:2327 | frame wait = max(5000, required + 2000) on wall or audio | required samples | local `kAudioSampleRateHz = 48000` | frame acquisition |
| 62 | src/gui/modem/streaming_ofdm_decode.cpp:301-318 | MC-DPSK burst stall = feed stopped for needed + 1000 ms of wall time | samples | local `kRateHz = 48000` | MC-DPSK continuation |
| 63 | include/ultra/ofdm_link_adaptation.hpp:180-196; src/gui/modem/streaming_decode_policy.hpp:28-56 | `minSamplesForCWCountExplicit` (2 + ceil) x modulator sps; `estimateRobustOFDMControlSamples` restates it | mod, carriers, pilots, sps | wire (from the modulator) | decoder slicing (streaming_ofdm_decode.cpp:255, 567, 573, …) |
| 64 | src/waveform/ofdm_chirp_waveform.cpp:1653-1659 | `getSamplesPerSymbol` fallback CP = fft/4 (MEDIUM) | – | **1280 instead of 1120** (acknowledged at ofdm_link_adaptation.hpp:177-178) | fallback only (no modulator) |
| **H. Frontends: lead/tail, PTT, key-down end, defer** ||||||
| 65 | src/protocol/connection_policy_tx.hpp:19-24, 29-31, 33-47, 49-92 | lead 150, tail 50 (env `ULTRA_TX_LEADIN_MS` / `_TAIL_MS`), relay floor 30; `ownTxReleaseMs` = VOX + 30 (PTT: 0) | vox delay | – | src/gui/modem/modem_engine.cpp:964-984 (lead extended by the peer release at :971-975); ACK lead env `ULTRA_TX_ACK_LEADIN_MS` (modem_engine.cpp:804-807); app.cpp:2239; ultra_tnc.cpp:791 |
| 66 | src/gui/widgets/settings.hpp:68-69; src/gui/app.cpp:3527-3528, 4551 | GUI PTT: `tx_delay_ms` 50 (`SDL_Delay` before audio), `tx_tail_ms` 50 after played-out | operator settings | not in any protocol model | GUI only |
| 67 | src/tnc/tnc_bridge.hpp:286; src/tnc/tnc_bridge.cpp:1185-1193 | TNC PTT tail `kPttTailMs = 200` (20 ms tick); no pre-audio delay | – | ≠ GUI 50/50 | TNC only |
| 68 | src/gui/app.hpp:170-178; app.cpp:3471-3472; tools/ultra_tnc.cpp:710-712, 774 | own key-down end = queue + floor(samples/48) + 100 ms (GUI sim; TNC copies it "the GUI's keyedUntilAfterQueuing") | samples | third/fourth own-air-end model | tx_active, radio-path restart (app.cpp:1444-1446) |
| 69 | src/gui/audio_engine.cpp:443-444, 490-493; audio_engine.hpp:129 | measured air end = now + (buffer + handed) samples; RX recovery = 20 + capture buffer | device | measured | `isTxPlayedOut` (app.cpp:4543, ultra_tnc.cpp:543, 865) |
| 70 | app.hpp:229-233 | carrier-sense TX defer: `kMaxTxDeferMs = 4000` ("~one max OFDM burst"), in-QSO 40000, quiet guard 2000 | – | the max burst is 12000 (#1) | GUI only (app.cpp:3182, 3288, 3314) |
| 71 | src/ota_channel_core/ota_channel_core/session_config.hpp:78-80 | OTASim `ptt_lead_ms 150`, `ptt_tail_ms 50`, `tr_recovery_ms 20` | – | copies #65 and #69 by hand (comment at :74) | session_context.cpp:221-239 |
| **I. Tools that recompute airtime** ||||||
| 72 | tools/gui_qso_scenario.sh:229, 261-266; tools/analyze_transfer.py:686, 700; tools/analyze_fading_sweep.py:18; tools/transfer_time_budget.py:125 | gate ceiling: 59 carriers, `48000/1152`, pilot table R1/2 → **5**, R2/3 → **5** (code: 8); analyzer burst = 1200 + n x frame, fallback 1272; budget fallback 1.237 s | – | long CP and stale pilots vs wire | gate timeout; offline analysis |

### Same airtime, different models

1. **Wideband data frame, long CP vs wire.** `wideOFDMFrameTiming` (connection_policy_timing.hpp:178-201) uses 1152 samples per symbol. The encoder, `wideOFDMWireFrameSamplesForCodewords` (:134-142) and decoder slicing (`ofdm_link_adaptation.hpp:180-196`) use 1120. Consequence: +2.9 % on every frame (1272 vs 1237 ms). This one model feeds `wideOFDMBurstAirtimeMs`, hence the PA ceiling frame budget (#11), the ARQ scalar (#23), the narrow-free control guards (#45-#52), the latent cycle (#20), `publishToneAckAirtimeCap` (#34), `sessionDataRateBps` (#18) and the gate ceiling (#72). The per-round RTO (#19, #22) uses the wire model.

2. **Wideband burst, three models and none is the wire.**
   - `wideOFDMBurstAirtimeMs` (:229-245): anchor + N frames, no descriptor, no guards. 7560 ms in the example.
   - `wideOFDMWireBurstSamples` / `physicalDataRoundTiming` (connection_rate.cpp:1222-1224): anchor + descriptor + N frames + guards. 7794 ms.
   - The encoder (streaming_encoder.cpp:743-745) leaves out the chirp on warm descriptors: 6594 ms.

   Consequences: the sender's deadline carries a 1.2 s phantom chirp (known load-bearing slack, memory note 2026-12-04). The PA-duty budget is about 1 s pessimistic for warm groups. `noteDataBurstKeydown`'s modelled own air end (connection_rate.cpp:1287-1294) runs 1.2 s late.

3. **Wideband sender RTO, two formulas.**
   - `computeWideOFDMAckTimeoutMs` (connection_policy_arq.hpp:331-357) counts the burst twice. It is the `tx_burst` term and again inside `physical_sack_hold` (= burst + 30). This is the double count that BUG-ACK-TIMEOUT-DOUBLECOUNT removed from the other formula. Result: 24398 ms.
   - `unifiedBurstAckTimeoutMs` / `physicalDataRoundTiming` (:397-430; connection_rate.cpp:1245) give 17583 ms for 5 frames.

   The resend fires at the per-round value (`rearmTransmittedDataFrames`, selective_repeat_arq.cpp:2041). The scalar still drives `peerSilentLinkLostMs`, `peerStoppedFeedingMs` (connection_session.cpp:673, 688), the follow's `rto_o` (connection_follow.cpp:785), the monitor's link-loss horizon (monitor_station.cpp:190) and the tone-monitor arm window (connection_arq.cpp:1421).

4. **MC-DPSK burst, five models.** The wire is chirp + training/ref **once** + N x data-only (streaming_encoder.cpp:644-651 = `mcDpskBurstAirtimeMs` :512-521, 17007 ms).
   - `computeMCDPSKAckTimeoutMs` (:503-520) prices N x `data_ms`: overhead per frame, no chirp, 16191 ms (816 ms short).
   - `publishToneAckAirtimeCap` (connection_data.cpp:1462-1466) uses N x `data_ms`.
   - `mcDpskBurstSpanMs` (connection_follow.cpp:353-365) uses N x `data_ms` + ack + hold.
   - `followFallbackSmallWindowMs` (connection_policy_follow.hpp:127-129) uses N x frame + ack + 2 x (150 + 50).
   - `mcDpskFirstProbeAfterCleanBursts` (connection_policy_rungs.hpp:309-312) uses N x data + RTO, which counts the burst twice.

5. **The ACK itself.** The real ACK is a 34-symbol tone burst of 0.41-6.8 s (tone_burst_constants.hpp:128-149, 411-414). It is priced as:
   - a 1-codeword OFDM frame at the **data** rung (`computeWideOFDMAckTimeoutMs` via `timing.ack_ms`, :345);
   - a QPSK R1/4 OFDM control frame of 216 ms (`unifiedBurstAckTimeoutFromPhysicalGeometryMs` :384-389);
   - 2 x a narrow control frame (2 x 1073 ms, :602);
   - a v2 control codeword at the data constellation (MC-DPSK `ack_ms`, 3648 ms for 16-FSK-F);
   - 34 x 100 ms = 3400 (`kLongestAckMs`, connection_arq.cpp:713). The code comment says "the LONGEST staircase rung", but the longest rung is 200 ms = 6800 ms (`kStaircaseSymbolMs.back()`, used as such at connection_data.cpp:1491).

   Each deadline then needs a cap (#34, #35) to force the ACK back into the slot.

6. **Receiver group timeout vs the sender's model of it.** The receiver uses `burstGroupTimeoutMs` = max(**8000**, 1.5 x remaining + 3000) from first-member decode (streaming_burst_interleave.cpp:390-399). The sender's `rx_response_ms` = remaining/2 + 3000 (connection_policy_arq.hpp:386) says it uses "the SAME formula family". It drops the 8 s floor (`BURST_TIMEOUT_MS_BASE`, streaming_decoder.hpp:2277). For a 2-frame wideband group the receiver's fast-NACK keys about 6763 ms after burst end; the sender budgets 3618 ms. The 3145 ms difference is absorbed only by the 1200 phantom anchor + 1500 slack + 1400 decode margin (the risk of a collision was not verified in a run).

7. **500 Hz ACK slot vs 500 Hz RTO.** `computeNarrowOFDMAckTimeoutMs` prices anchor + descriptor + N frames (:590-592). `publishToneAckAirtimeCap` prices only N x data (connection_data.cpp:1468-1470). On an anchored 500 Hz burst the cap allows a 3.4 s ACK where 3.07 s is left (example above). The anchor-measured cap (#35) does not cover 500 Hz: it prices the wideband anchor, and 500 Hz groups do not stamp it (connection_data.cpp:1497-1503).

8. **"Latest end of a turn after an anchor", three constants.**
   - `maxWideOFDMPhysicalTurnAfterAnchorTrainingMs` = 12000 + 216 = 12216 (connection_policy_timing.hpp:223-227), the provisional air gate.
   - `kAnchoredBackstopWindowMs` = 12000 + 1410 + 1200 = 14610 (connection_policy_arq.hpp:36), the backstop. Both are timed from the training start.
   - `kDescriptorLostReverseTxHoldMs` = 13000 (:27-28).

   The 1410 "full descriptor" already contains the 1200 chirp that lies before the training start.

9. **The handshake frame's key-down.** `handshakeControlFrameAirtimeMs` adds 2 x 100 ms inter-frame guard (connection_policy_timing.hpp:537-538). `robustControlRoundTripMs` adds lead 150 + tail 50 instead (connection_session.cpp:766-770). It also hard-codes 8 carriers / 1024 sps; the former reads `config_.mc_dpsk_*`. The totals agree only by coincidence (200 ms).

10. **Own key-down end, four trackers.**
    - Connection's modelled play-head `last_data_burst_end_` (steady clock + #19 with the phantom chirp, connection_rate.cpp:1287-1294).
    - GUI sim `tx_end_time_` = floor(samples/48) + 100 ms (app.cpp:3471-3472, app.hpp:170-178).
    - TNC `tx_keyed_until_ms_` copies the GUI rule (ultra_tnc.cpp:710-712, 774).
    - AudioEngine `tx_air_end_ns_` is measured (audio_engine.cpp:443-444).

    None includes the GUI `tx_delay_ms` (app.cpp:3528) or the lead-in extension by the peer release (modem_engine.cpp:971-975).

11. **PTT tails: GUI 50 ms vs TNC 200 ms.** GUI `tx_tail_ms` = 50 (settings.hpp:69) plus `tx_delay_ms` = 50 before audio (settings.hpp:68). TNC `kPttTailMs` = 200 (tnc_bridge.hpp:286) and no pre-delay. OTASim models 150 / 50 / 20 (session_config.hpp:78-80). The protocol announces a 0 ms release for PTT (`ownTxReleaseMs`, connection_policy_tx.hpp:29-31): "the modem's own tail and the peer's lead-in already cover a PTT release". The TNC's 50 + 200 + 20 recovery exceeds the peer's 150 lead-in by 120 ms. The simulator never exercises the 200 ms (it uses 50).

12. **Lead/tail constant vs configured.** `kDefaultTxLeadInMs` / `kDefaultTxTailMs` (constants, connection_policy_tx.hpp:19-20) price the backstop and ACK caps (connection_policy_arq.hpp:49, 67, 87), `turnRequestRetransmitMs` (connection_session.cpp:706-708), `robustControlRoundTripMs` (:767-770), the follow (connection_follow.cpp:468) and the data-turn guard (connection_handlers.cpp:1161). `configuredTxLeadInMs()` / `configuredTxTailMs()` (env) price `lightTurnRequestRetransmitMs` (connection_session.cpp:745) and the real TX (modem_engine.cpp:964-978). Setting `ULTRA_TX_LEADIN_MS` changes the air but only half the deadlines.

13. **Monitor copies.** The monitor prices wideband RTO with the scalar (#23, monitor_station.cpp:185-193), not the per-round #22. It copies `peerSilentLinkLostMs` verbatim (monitor_station.cpp:219-226; the comment says "mirrored here until they move to connection_policy"). Its close horizon is the unstretched 30 s default (monitor_station.cpp:287-291), while `disconnectHardTimeoutMs` stretches it off wideband (connection_session.cpp:964-973).

### Disagreements (other)

- **Narrow anchor reads as 0 in session guards.** `currentBurstAnchorAirtimeMs` (connection.cpp:1122-1130) returns 0 for OFDM_NARROW although the 500 Hz anchor is 1200 ms (`kNarrowOFDMFullAnchorExtraMs`). Every narrow `dataTurn*Guard`, `turnRequest*`, `modeChangeRetryMs` and `disconnect*` (#45-#52) omits it.
- **`ack_ms` means two things.** In `wideOFDMFrameTiming` it is a 1-codeword frame at the data mod/rate (:186-188). In `narrowOFDMFrameTiming` it is the QPSK R1/4 control frame (:556-569). Callers read the field as "control airtime" in both.
- **MC-DPSK "control frame" at the data constellation.** `currentControlFrameAirtimeMs` prices it with `data_modulation_` (connection.cpp:1113-1117). The control profile is fixed at DBPSK R1/4 (streaming_control_profile.hpp:32-34). At 16-FSK that is 3648 ms vs the DBPSK 1-codeword frame.
- **Stale comment on `unifiedBurstAckTimeoutMs`.** connection_arq.cpp:1319-1326 says the free function "takes max(it, wideOFDMSackDelayMs)". The function discards the SACK delay (`(void)configured_sack_delay_ms`, connection_policy_arq.hpp:424).
- **`kMaxTxDeferMs = 4000` is documented as "~one max OFDM burst"** (app.hpp:229). The burst ceiling is 8600-12000 ms (connection_policy_timing.hpp:26, 279, 301).
- **Literal 12000 and literal 48.** `deferredToneAckBudgetMs` hard-codes 12000 (= `kMaxBurstAirtimeCeilingMs`) and `/48` (connection_policy_arq.hpp:217-218); station_core.cpp:391 repeats `/48`. The 48 kHz rate is restated as a literal at least 7 more times: tone_burst_constants.hpp:58, streaming_sync_acquisition.cpp:1658, streaming_ofdm_decode.cpp:314, streaming_burst_interleave.cpp:394, app.cpp:3471, tools/gui_qso_scenario.sh:264, tools/analyze_fading_sweep.py:18.
- **Eight independent 8000 ms constants:**
  - `ARQConfig::ack_timeout_ms` (selective_repeat_arq.hpp:19)
  - `kWideOFDMAckTimeoutFloorMs` (connection_policy_arq.hpp:220)
  - `kInteractiveToneAckWindowMs` (connection_arq.cpp:30)
  - `BURST_TIMEOUT_MS_BASE` (streaming_decoder.hpp:2277)
  - `kRetxTroughDeferAbsCapMs` (connection_policy_arq.hpp:288)
  - `8000u` per extra frame in the narrow clamp (:613)

  None is derived from the others or from geometry.
- **Hard-coded 1410 descriptor.** `kAnchoredBackstopWindowMs` (connection_policy_arq.hpp:36) hard-codes 1410 = anchor + wire descriptor. Its neighbour `maxWideOFDMPhysicalTurnAfterAnchorTrainingMs` computes the descriptor from geometry (216, long CP).
- **Stale comments.**
  - `burstAirtimeBudgetFrames` (connection_arq.cpp:1276) prices QPSK R2/3 cw 8 at "1392 ms/frame". That is the sp5 grid; R2/3 runs sp8 (`ofdm_link_adaptation.hpp:69-75`), so 1272 ms long CP.
  - `latentRateCandidateGeometryFor` says "the window's 4-codeword frames" (connection_arq.cpp:1151); narrow frames are 8+ codewords.
- **`retxTroughDeferMs` uses a different elapsed clock.** It subtracts `elapsedSinceLastDataBurstEndMs` (connection_rate.cpp:1308-1316), i.e. the modelled play-head with the phantom chirp (#2 above), not the frontend's measured air end.
- **Gate timeout pilot table** (tools/gui_qso_scenario.sh:229): R1/2 and R2/3 at sp5; the code uses sp8. Its OFDM floors at :293 (2.5 / 5 / 14) are not the code's (0.5 / 2.0 / 14). Both only loosen a timeout.

### Proposed single home

Two modules. Every timeout reads the first; every deadline is one function of the second. Neither restates a constant.

```cpp
// src/phy/airtime.hpp — THE airtime model: built from the same presets/config objects the encoder
// uses (ModemConfig, MultiCarrierDPSKConfig, ChirpConfig, tone-ACK constants); CTest pins
// burstSamples() == StreamingEncoder::encodeBurstLight(...).size() for every (mode, shape).
struct BurstShape { WaveformMode mode; Modulation mod; CodeRate rate; int cw;
                    size_t frames; bool chirp; bool descriptor; bool group_start_anchor; };
uint64_t frameSamples(const PhyGeometry&, Modulation, CodeRate, int cw);   // LTS/training + data
uint64_t controlFrameSamples(const PhyGeometry&);                          // descriptor / v2 control
uint64_t anchorSamples(const PhyGeometry&);                                // dual chirp + gaps
uint64_t burstSamples(const PhyGeometry&, const BurstShape&);              // exactly the wire
uint64_t toneAckSamples(uint32_t symbol_ms);  uint32_t longestToneAckMs();
struct Keying { uint32_t lead_ms, tail_ms, ptt_lead_ms, ptt_tail_ms, tr_recovery_ms, vox_hang_ms; };
uint32_t keyedMs(const Keying&, uint64_t waveform_samples);                // GUI, TNC, OTASim all read this

// src/protocol/round_timing.hpp — one half-duplex round model, every deadline derived from it
struct Round { uint32_t burst_ms, rx_close_after_end_ms, decode_margin_ms, ack_max_ms, sack_hold_ms; };
Round round(const PhyGeometry&, const BurstShape&, const Keying&);
uint32_t senderRto(const Round&);                // replaces #22 #23 #25 #26 (+ #32 table)
uint32_t receiverGroupTimeoutMs(const Round&);   // replaces #58; the sender's rx term IS this
uint32_t ackSlotMs(const Round&, int64_t since_anchor_ms); // replaces #34 #35 #36 kLongestAckMs
uint32_t controlExchangeMs(const PhyGeometry&, const Keying&); // replaces #45-#52, #40, #49
uint32_t linkLossMs(uint32_t rto, int retries);  // replaces #53 and the monitor copy
uint32_t maxTurnAfterAnchorMs(const PhyGeometry&); // replaces #13 #36 #37
```

**Become callers of the two modules:**
- `Connection::configureArqForCurrentDataMode`, `finalizeUnifiedBurstWindow`, `publishToneAckAirtimeCap`, `burstAirtimeBudgetFrames`, `latentRateCandidateGeometryFor`
- every `Connection::*Ms()` guard (#40-#57)
- `StreamingDecoder::burstGroupTimeoutMs` and the air gates (#13, #36, #58)
- `StationCore` (#35, #38)
- `MonitorStation::sessionArq` / `SessionFollower` (#44, #53 copy)
- `ModemEngine::postProcessTx`, GUI `keyedUntilAfterQueuing`, TNC `tx_keyed_until_ms_` and `kPttTailMs`, the GUI `tx_delay_ms` / `tx_tail_ms` (as `Keying` fields)
- OTASim `SessionConfig` defaults (#71)
- the tools, through a `ultra_report airtime` CLI instead of awk/Python constants (#72)

**Deleted:**
- `kWideOFDMSymbolSamples` / `kWideOFDMLongCPSamples`, `wideOFDMFrameTiming`, `wideOFDMBurstAirtimeMs`, `wideOFDMWireBurstSamples`, `computeWideOFDMAckTimeoutMs`, `wideOFDMSackDelayMs`
- the `ack_ms` fields of both timing structs
- the integer `mcDpskWindowSizeForTiming` overload
- `kAnchoredBackstopWindowMs`' literal 1410, `kDescriptorLostReverseTxHoldMs`, `kLongestAckMs`
- `kMedianNonDataCycleMs` (both copies; make it a measured median)
- the eight 8000 literals (each becomes a derived floor or goes)
- `CHIRP_SAMPLES`, the restated `kFullAnchorSearchWindowMs` / structure-window constants (read them from `SyncController`)
- `OFDMChirpWaveform::getSamplesPerSymbol`'s CP fallback
- the monitor's `peerSilentLinkLostMs` copy

**Kept as policy inputs, not geometry:** the PA ceiling (8600 / 11500 / 12000), `kFollowPatienceMs`, `kLinkLossSilenceFloorMs`, `kMcDpskMaxWindow`.

### Not verified
- Whether the receiver's 8 s floor (#58) actually makes a fast-NACK on 2-frame wideband groups land after the sender's resend. The numbers say the margin is ~0.8 s plus ACK length; no run checked it.
- Whether `StreamingDecoder`'s `mc_dpsk_config_` geometry (streaming_mcdpsk_decode.cpp:284) always equals `ConnectionConfig`'s 8 carriers / 1024 sps (connection.hpp:85-86). The decoder's `MultiCarrierDPSKConfig` default is 512 sps (multi_carrier_dpsk_config.hpp:30). ModemEngine's override was not traced.
- The exact narrow handshake airtime: my arithmetic gives ~9.5 s; comments say 9.3 s.
- Whether the RTO is armed after the lead-in extension by the peer's VOX release (modem_engine.cpp:971-975). Not traced to the timer start.
- Whether `ULTRA_TX_ACK_LEADIN_MS` is priced anywhere: no reference found outside modem_engine.cpp:804-807.
- The receiver's 500 Hz descriptor-skip path: whether any 500 Hz timer prices the shorter steady burst. #25 says it "always prices" the anchor; not checked further.

## 6. Rung tables

Source: `.claude/worktrees/land-d` @ 68bc2147, paths relative to its root. Every file:line was read with grep -n / sed -n.

Three vocabularies share the word "rung": (a) a data rung = (modulation, code rate), indexed by the canonical `kRungIdx*` (OFDM 1..12) and the MC-DPSK rung list (16-FSK, 16-FSK-F, DQPSK); (b) `LadderRungId`, a waveform-level id (ROBUST_LOW..OFDM_NARROW) carried in 3 wire bits; (c) the tone-ACK "staircase rungs" (`tone_burst_constants.hpp:144`), which are ACK symbol durations and are out of scope here.

### Per-rung values as the code holds them today (OFDM)

| idx | rung | wide ladder anchor A/G/M (`waveform_selection.hpp:247-269`) | narrow ladder (`:207-212`) | latent θ wide (`latent_rate_controller.hpp:176-193`) | latent θ narrow (`:249-264`) | EVM η dB (`evm_rate_selector.hpp:124-142`) | MI gap bits (`:186-199`) → true SNR at P=0.5* | cw wide / narrow (`connection_policy_timing.hpp:324-386`) | pilot sp (`ofdm_link_adaptation.hpp:53-118`) | window (`connection_policy_arq.hpp:234-244`) |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | QPSK R1/4 | 8 / 8 / 14 (floor; only marks "enabled") | fallback floor | 4.9 | -2.0 | 3.8 | 0.090 → -2.15 | 4 / 8 | 5 | 8 |
| 2 | QPSK R1/2 | 10 / 10 / 18 | 8 | 7.3 | 0.2 | 4.7 | 0.050 → 0.84 | 8 / 8 | 8 | 8 |
| 3 | QPSK R2/3 | 12 / 15 / 20 | 12 | 10.3 | 2.8 | 6.05 | 0.040 → 2.82 | 8 / 8 | 8 | 16 |
| 4 | QPSK R3/4 | 15 / 20 / off | 15 | 12.3 | 4.4 | 6.65 | 0.035 → 3.87 | 8 / 8 | 8 | 16 |
| 5 | 8PSK R2/3 | 16 / 17 / off | 17 (top) | 14.7 | 7.4 | 9.1 | 0.055 → 6.74 | 12 / 8 | 8 | 16 |
| 6 | 8PSK R3/4 | off / off / off | - | 17.1 | 9.4 | 10.0 | joint 0.045 | 12 / 8 | 8 | 16 |
| 7 | 16QAM R1/2 | off / off / off | - | 13.7 | 7.8 | 10.85 | joint 0.045 | 16 / 11 | 8 | 8 |
| 8 | 16QAM R2/3 | off / 26 / off | - | 17.8 | 11.0 | 11.75 | 0.040 → 8.60 | 16 / 11 | 8 | 16 |
| 9 | 16QAM R3/4 | off / 27 / off | - | 19.5 | 13.0 | 12.3 | 0.035 → 9.90 | 16 / 11 | 8 | 16 |
| 10 | 32QAM R2/3 | off / 28 / off | - | 22.3 | 17.8 | 15.5 | 0.050 → 12.21 | 16 / 13 | 8 | 16 |
| 11 | 64QAM R2/3 | off / 30 / off | - | 24.5 | 19.6 | 17.4 | 0.030 → 13.32 | 16 / 16 | 8 | 16 |
| 12 | 64QAM R3/4 | off / 32 / off | - | 25.7 | 22.0 | 17.95 | 0.030 → 15.01 | 16 / 16 | 5 | 16 |

*True SNR where BICM MI per bit = R + gap, computed by me from `src/ofdm/bicm_mi_table.hpp` (python over the table, linear interpolation); not a number in the code.

### Sites

| # | file:line | table / property | rungs listed (order) | index scheme | callers (file:line) |
|---|---|---|---|---|---|
| 1 | `include/ultra/types.hpp:62-78` | `Modulation` enum | DBPSK0 BPSK1 DQPSK2 QPSK3 D8PSK4 QAM8=5 QAM16=6 QAM32=7 QAM64=8 QAM256=10 MFSK16=11 MFSK16_FAST=12 | enum value, sent raw on the wire | everywhere |
| 2 | `include/ultra/types.hpp:156-165` | `CodeRate` enum | R1_4 R1_3 R1_2 R2_3 R3_4 R5_6 R7_8 | enum value; `static_cast<uint8_t>` used as rate order (`ofdm_link_adaptation.hpp:131`, `connection_handlers.cpp:627`) | everywhere |
| 3 | `include/ultra/types.hpp:108-125` | bits per symbol | all modulations | switch | `ofdm_link_adaptation.hpp:156`, `connection_policy_rungs.hpp:162`, `connection_policy_timing.hpp:381`, `modem_engine.cpp:1021` |
| 4 | `include/ultra/types.hpp:168-179` | code-rate value (rounded: 0.667, 0.333, 0.833; unknown → 0.5) | all rates | switch | `evm_rate_selector.hpp:208`, `handshake_mfsk.hpp:100`, `modem_engine.cpp:1022`, `types.hpp:291` |
| 5 | `src/fec/ldpc_rate_blocks.hpp:22-30` | LDPC info/parity blocks (exact rate = info/24); called "THE one table" (`:3`) | R1/4 R1/2 R2/3 R3/4 R5/6, else R1/2 | switch | `frame_v2.hpp:879-886` (info bits, bytes per cw), codec |
| 6 | `src/protocol/frame_v2.hpp:814-823` | `isImplementedCodeRate` | R1/4 R1/2 R2/3 R3/4 R5/6 | switch | `frame_v2.hpp:853-855`, `waveform_selection.hpp:418-423` |
| 7 | `src/protocol/frame_v2.hpp:828-845` | `isWireModulation` | all but AUTO (incl. QAM256, BPSK, D8PSK) | switch | `frame_v2.hpp:853-863` |
| 8 | `src/protocol/waveform_selection.hpp:148-154` | `kOFDMCodeRateDescriptors`: per-RATE exact code rate + wideband cw (R1/4 → 4, else 8) | R1/4 R1/2 R2/3 R3/4 R5/6 | linear find (`:157-164`); unknown → R1/4 fallback (`:166-168`) | `ofdmCodeRateValue :549-554`, `estimateWideOFDMRawBps :536-539`, `recommendCWCount connection_policy_timing.hpp:329-330`, `recommendCWCountForFading :418-419`, `ofdmWindowSize connection_policy_arq.hpp:236-237` |
| 9 | `src/protocol/waveform_selection.hpp:207-212` | `kNarrowCoherentLadder` (one fading-safe in-band threshold per rung) | 8PSK R2/3, QPSK R3/4, QPSK R2/3, QPSK R1/2 (walk high→low; else QPSK R1/4) | array order | `selectNarrowCoherentOFDM :274-281` ← `recommendDataMode :687`; `main.cpp:694-696` |
| 10 | `src/protocol/waveform_selection.hpp:223-269` | `kWideCoherentLadder`: per-class connect anchors (A/G/M) + "enabled" (any column < `kRungDisabledDb`, `:127`) | 64QAM R3/4, 64QAM R2/3, 32QAM R2/3, 16QAM R3/4, 16QAM R2/3, 8PSK R3/4, 8PSK R2/3, 16QAM R1/2, QPSK R3/4, R2/3, R1/2, R1/4 | array order (≠ canonical index order) | `selectCoherentOFDM :285-294` ← `recommendDataMode :697`, `selectOFDMCodeRate :560`; `coherentRungLocallyEnabled :482-493` ← `latent_rate_controller.hpp:437`, `evm_rate_selector.hpp:456,501`, `connection_rate.cpp:356`, `streaming_ofdm_decode.cpp:3868`, snaps `:504,514` |
| 11 | `src/protocol/waveform_selection.hpp:304-318` | canonical OFDM rung index `kRungIdx*` 1..12 (also the tone-ACK word) | QPSK R1/4..R3/4, 8PSK R2/3, R3/4, 16QAM R1/2, R2/3, R3/4, 32QAM R2/3, 64QAM R2/3, R3/4 | enum 0..12; bit 4 = startup-probe flag (`:324-328`) | `coherentRungIndexFor :331-356` / `coherentRungFromIndex :359-375` (switch pair, ~40 callers) |
| 12 | `src/protocol/waveform_selection.hpp:470-478` | entry bootstrap cap (first group at QPSK R1/2) | idx ≤ 2 kept | index compare | `connection_handlers.cpp:654` |
| 13 | `src/protocol/waveform_selection.hpp:500-519` | snap to enabled (down/up); claims "canonical order is monotone in speed" (`:497-499`) | 1..12 | index walk | `connection_rate.cpp:109,393,473,490,544,589,951,957` |
| 14 | `src/protocol/waveform_selection.hpp:526-533` | `moreRobustOfdmCodeRate` (escape step on RATE only) | R3/4→R2/3→R1/2→R1/4 | rate switch | `connection_rate.cpp:157` |
| 15 | `src/protocol/waveform_selection.hpp:535-547` | raw bps per rung (`kOFDMWideSymbolSamples` 1024+128, `:136`) | any | formula | `connection_rate.cpp:21-29` (`isFasterMode`, used `:1016,:1061`), `waveform_selection.hpp:640` (called with **DQPSK**) |
| 16 | `src/protocol/waveform_selection.hpp:570-606` | `capInitialOFDMRate` (QPSK ≥18 dB on fading → R2/3) | QPSK only | rate | `connection_handlers.cpp:616`, `connection_follow.cpp:312` |
| 17 | `src/protocol/waveform_selection.hpp:655-700` | `recommendDataMode`: MC-DPSK branch "always DQPSK R1/4" (`:678-683`) | - | - | `connection_handlers.cpp:25`, `connection_follow.cpp:311` |
| 18 | `src/protocol/waveform_selection.hpp:710-727` | `estimatedBitrateBpsForMode` hard-codes 386 / 375 / 2208 ("DQPSK R1/2, 53 data carriers") | per waveform | switch | `protocol_engine.cpp:1100`, `tnc_bridge.cpp:1226` |
| 19 | `src/protocol/waveform_selection.hpp:392-424` + `latent_rate_controller.hpp:87-99` + `connection_handlers.cpp:626-631` | env force parse (R5_6 accepted, no MFSK), `ULTRA_MAX_OFDM_RATE` ceiling | - | string / index | `connection_handlers.cpp`, `connection_rate.cpp:376` |
| 20 | `include/ultra/ofdm_link_adaptation.hpp:53-118` | pilot spacing per (mod, rate): coherent R1/4-R1/3 → 5, R1/2-R2/3 → 8, R3/4 → 8 (32/64QAM 5); differential 8/10/15 | rate × mod | switch | 25 sites, e.g. `connection_policy_timing.hpp:122,555,558`, `modem_mode.cpp:174,216,268,412`, `streaming_ofdm_decode.cpp:3574,3682,3692,3872`, `ofdm_chirp_waveform.cpp:247,594,758`, `modem_dual_listen.cpp:369`, `waveform_selection.hpp:540`, `connection_rate.cpp:2037,2041` |
| 21 | `include/ultra/ofdm_link_adaptation.hpp:126-135` | `sameGridLowerRates` (lone-frame rate retry) | R1/4 R1/2 R2/3 R3/4 R5/6 (literal list) | enum order | lone-rate retry (decoder) |
| 22 | `include/ultra/ofdm_link_adaptation.hpp:10-39` | `isCoherentModulation` (incl. QAM256), `isOfdmCarriedModulation` (BPSK..QAM64) | - | switch | `ofdmWindowSize`, `recommendCWCountForFading :413`, `modem_engine.cpp:748` |
| 23 | `src/protocol/connection_policy_timing.hpp:63-75` | narrow burst cw (16) / frame cw (8), `narrowOFDMBurstFrames` | every narrow rung | formula | `connection_arq.cpp:1055,1162,1335,1659`, `connection_rate.cpp:870`, `connection_policy_arq.hpp:114,121`, `monitor_station.cpp:177`, `tools/tx_golden.cpp:353,366` |
| 24 | `src/protocol/connection_policy_timing.hpp:324-386` | `recommendCWCount` (wide: rate table + mod if-chain 8PSK 12, 16QAM 16, 32/64QAM 16; narrow: (8·bits+1)/3; MC-DPSK: DBPSK/16-FSK-F 3, else via R1/4 descriptor = 4) | per (mod, rate, waveform) | if-chain | `connection_handlers.cpp:721,886,1349`, `connection_rate.cpp:797,847,1602,1934`, `connection_follow.cpp:411`, `modem_mode.cpp:193`, `station_action.cpp:103`, `monitor_station.cpp:184,416`, `measure_ack_fer.cpp:393`, `fading_index_sweep.cpp:171` |
| 25 | `src/protocol/connection_policy_timing.hpp:295-305` | `burstAirtimeCeilingMs`: "dense rung" = idx ≥ `kRungIdxQam8R23` | idx ≥ 5 | index compare | `connection_rate.cpp:820,862` |
| 26 | `src/protocol/connection_policy_arq.hpp:234-244` | ARQ window per rung: coherent & rate ≥ R2/3 → 16 else 8 | by rate | descriptor compare | `connection_rate.cpp:817,860`, `monitor_station.cpp:190` |
| 27 | `src/protocol/connection_policy_rungs.hpp:43-44` | `kMcDpskRungModulations` | 16-FSK, 16-FSK-F, DQPSK | array index 0..2 | `streaming_mcdpsk_decode.cpp:122,157,543,693,733`, `connection_follow.cpp:125,179`, `connection_policy_rungs.hpp:262-273,303-306` |
| 28 | `src/protocol/connection_policy_rungs.hpp:59-64` | MC-DPSK up-step margins: 3 dB, 11 dB; DPSK step 6.02 dB | indexed by lower rung (by explicit mod compare) | - | `streaming_mcdpsk_decode.cpp:808` |
| 29 | `src/protocol/connection_policy_rungs.hpp:84-103` | session rung word: 0 none, 1..12 OFDM, 13..15 MC-DPSK; decode helpers | - | `13 + index` | encode `connection_follow.cpp:154,333,556,648,725,748`, `connection_session.cpp:417`; decode `connection_follow.cpp:190,200,329,380,381,613,615` |
| 30 | `src/protocol/connection_policy_rungs.hpp:127-139` | `flatFadingRungCommand`; `narrowRungCap` (8PSK R2/3, or 64QAM R3/4 when steady) | - | index | `connection_rate.cpp:679,702` |
| 31 | `src/protocol/connection_policy_rungs.hpp:262-283` | `mcDpskRungBelow` / `mcDpskControlRungBelow` (DBPSK → 16-FSK) | MC-DPSK | array | `streaming_mcdpsk_decode.cpp:463`, link_control_plan |
| 32 | `src/protocol/connection_policy_selection.hpp:43-116` | `LadderRung` / `ladderRungForId` (ROBUST_LOW 16-FSK cw3, ROBUST_MID 16-FSK-F cw3, ROBUST DQPSK cw4, STANDARD DQPSK cw4, OFDM_* QPSK R1/4); `rungForMCDPSKConfig` (DBPSK cw3 → ROBUST_MID) | MC-DPSK + waveform ids | `LadderRungId` (`frame_v2.hpp:62-70`) | `connection_handlers.cpp:528,721-729`, `connection_follow.cpp:395,399,453,539,787`, `connection_session.cpp:763`, `link_control_plan.hpp:93`, `modem_engine.cpp:327`, `modem_dual_listen.cpp:377`, `monitor_station.cpp:199`, `streaming_mcdpsk_decode.cpp:449`, `main.cpp:202-217`, `tools/mcdpsk_seed_junk.cpp:162` |
| 33 | `src/protocol/connection_policy_selection.hpp:155-226` | MC-DPSK connect sub-ladder thresholds (mid floor 5/6/7, DQPSK floor, 16-FSK crossover -11/-12 dB − 5.4) | 16-FSK, 16-FSK-F, DQPSK | - | `selectLadderRung :137-152`, `selectLadderRungPaprCorrected :273-293` ← `connection_follow.cpp:304`, connect pick |
| 34 | `src/protocol/mcdpsk_frame.hpp:37-50` | 16-FSK-F air bits = half (rate ~1/2); `carries()` `:63` | MFSK16_FAST special case | mod compare | `mc_dpsk_waveform.cpp:369`, `mcdpsk_data_combiner.cpp:31,131,150`, `connection_policy_timing.hpp:500`, `tools/mcdpsk_seed_junk.cpp:285` |
| 35 | `src/psk/multi_carrier_dpsk_config.hpp:129-196` | `mc_dpsk_presets` robust_low (DBPSK sps 2048), robust_mid (DBPSK 1024), robust (DQPSK 1024), level8 (DQPSK 512), narrowband | - | function names | `modem_engine.cpp:22`, `streaming_decoder.hpp:1829`, `streaming_encoder.hpp:271`, `waveform_factory.cpp:70,77`, `streaming_sync_acquisition.cpp:885`, `tools/peak_control_measure.cpp:263` |
| 36 | `src/protocol/latent_rate_controller.hpp:172-193` | wide θ (FER-50, ITU Good, LDPC-fit + turbo spacings) and slope 0.41 | idx 1..12 | switch | `thetaFor :331`, seed `:208-211`, `connection_rate.cpp` (best `:377`) |
| 37 | `src/protocol/latent_rate_controller.hpp:248-264` | narrow θ, slope 0.29 | idx 1..12 | switch | `:269-282`, `connection_arq.cpp:25` (`rateSwitchCarriesAnchor`) |
| 38 | `src/protocol/latent_rate_controller.hpp:296-298` | posterior grid: 61 bins, -5 .. +25 dB | - | - | `best() :428-465` |
| 39 | `src/protocol/evm_rate_selector.hpp:124-142` | EVM decode threshold η per rung | idx 1..12 | switch | `:156`, `:285-286,:539-540` (clip), `modem_engine.cpp:751` (peak-control headroom) |
| 40 | `src/protocol/evm_rate_selector.hpp:184-217` | MI code gap per rung, `exactCodeRate`, `miDecodeProbability` | idx 1..12 (no 8PSK R3/4, 16QAM R1/2: joint 0.045) | switch | `frameSuccessOn :307-315` |
| 41 | `src/protocol/evm_rate_selector.hpp:556-565` | `frameModSlot` QPSK..QAM64 → 0..4 | 5 constellations | switch | `thresholdOnFrames :546-553` |
| 42 | `src/ofdm/effective_snr.hpp:49-67` | `kModulations` QPSK..QAM64 + `indexOf` | 5 constellations | array | `evm_rate_selector.hpp:297` |
| 43 | `src/ofdm/dd_evm_model.hpp:59-83` | rectangular level sets per constellation, 8PSK order | BPSK QPSK 16/32/64QAM, 8PSK | switch | `evm_rate_selector.hpp:161` (`translateReadingDb`) |
| 44 | `src/protocol/link_abstraction.hpp:116-136, 242-256` | bits/carrier × rate (own switches), CSV rung calibration parser (qpsk, dqpsk, qam8, d8psk, qam16 only) | - | - | `tools/measure_ack_fer.cpp:767-797,1046` only |
| 45 | `src/protocol/connect_ack_tone.hpp:64-112` | tone CONNECT_ACK: mod 4 bits, rate 3 bits, cw−1 4 bits, LadderRungId 3 bits | - | bit fields | `connectAckFrameOf :117` |
| 46 | `src/protocol/frame_v2.hpp:72-89, 545-556, 570-591` | CONNECT_ACK / MODE_CHANGE `cw & 0x0F` + 3-bit LadderRungId; descriptor mod/rate/cw full bytes | - | bit fields | `frame_v2.cpp:734,1230` |
| 47 | `src/protocol/connection.cpp:224-249`, `connection_data.cpp:1411-1412,1590-1591,1644-1645,1654-1655`, `connection_rate.cpp:752-753,911-913,1950-1951` | rung word split/join `[rate_hint(3)|rung_cmd(2)]`, written out by hand at 3 pack and 7 unpack sites (3 bypass `decodeOfdmRungCommand`) | - | bits | - |
| 48 | `src/protocol/connection_rate.cpp:84-166` | escape landings: QAM16 → 16QAM R1/2 then QPSK R3/4; QAM8 → QPSK R3/4; else rate step | - | mod compare | `maybeEscapeStuckFrame` |
| 49 | `src/protocol/connection_rate.cpp:176-182, 516-521, 541-545`; `connection.cpp:225-229` | startup probe pair QPSK R1/2 → R2/3; fail cap R1/2 | idx 2, 3 | constants | - |
| 50 | `src/protocol/connection_arq.cpp:19-26` | `rateSwitchCarriesAnchor`: narrow θ < 3.0 dB → anchor | idx with narrow θ < 3 (QPSK R1/4, R1/2, R2/3) | - | `connection_rate.cpp:369`, `connection_arq.cpp:1462` |
| 51 | `src/gui/modem/streaming_control_profile.hpp:10-34` | OFDM control rung QPSK R1/4 (struct default **DQPSK**); MC-DPSK control DBPSK R1/4 | - | - | `streaming_decode_policy.hpp:45` |
| 52 | QPSK R1/4 control/floor rung hard-coded | `frame_v2.cpp:1554`, `connection_policy_timing.hpp:212,225,558`, `streaming_burst_interleave.cpp:1452`, `modem_dual_listen.cpp:365-371`, `ofdm_chirp_waveform.cpp:594,758`, `connection_rate.cpp:1952`, `waveform_selection.hpp:280,292,373` | - | literal | - |
| 53 | `src/gui/modem/streaming_ofdm_decode.cpp:3861-3887` | monitor rung groups (derived from #10, #11, #20, #24: a caller, not a copy) | idx 12..1 enabled | index | monitor ladder |
| 54 | Stale default rung configs | `streaming_decoder.hpp:395-404` and `streaming_encoder.hpp:41-49` (DQPSK, sp10), `streaming_encoder.cpp:95-98` (DQPSK sp10), `types.hpp:222` (sp2), `types.hpp:344` (sp10), `frame_v2.hpp:573` (BurstHeaderInfo DQPSK), `connection_policy_selection.hpp:47` (LadderRung DQPSK) | - | - | - |
| 55 | Names | `types.hpp:128-145` ("8PSK", "16FSK-F"), `modem_mode.cpp:15-28` ("8QAM"), `gui/widgets/controls.cpp:14-24` and `status.cpp:33-39` (no 8PSK/32QAM/16-FSK), `tools/tx_golden.cpp:118` | - | switches | GUI, logs |
| 56 | Parsers | `tools/sim/cli_enums.hpp:54-80` (no R5/6, no 16-FSK), `waveform_selection.hpp:394-428`, `tools/measure_ack_fer.cpp:237-245`, `link_abstraction.hpp:242-256`, `replay/event_timeline.cpp:338-370`, `main.cpp:1086-1091` | - | strings | - |
| 57 | `src/main.cpp:192-194` | `isOfdmDataModulation` = QPSK, QAM8, QAM16, QAM32 (**no QAM64**) | - | - | `main.cpp:271,637` |
| 58 | `src/main.cpp:553-560, 662, 691-697` | prx: all 12 OFDM rungs (disabled included); literal MC-DPSK list; narrow plan = QPSK R1/4 + narrow ladder | - | - | prx |
| 59 | `tools/peak_control_measure.cpp:179-185` | `kRungs` 10 rungs (no 64QAM) | - | - | tool |
| 60 | `tools/lowsnr_floor.cpp:249-253` | MC-DPSK rungs incl. DBPSK, 16-FSK R1/2 | - | - | tool |
| 61 | `tools/latent_anchor_fit.py:25-34`; `tools/latent_anchor_sweep.py:11-12` | ORDER (9 rungs), GEOM, ENABLED, θ tables "old"/"new" | 9 rungs, no 32/64QAM | list | offline |
| 62 | `tools/gui_qso_scenario.sh:210-241, 259-265` | bits per modulation (no 64QAM, no 16-FSK), rate → code rate + pilot spacing (R1/2 5, R2/3 5, R3/4 8), raw-bps formula with 1152-sample symbols | - | awk tables | `estimate_exit_after :243` |
| 63 | `include/ultra/types.hpp:289-292`, `src/gui/modem/modem_engine.cpp:1021-1026` | throughput from config (not the rung's grid) | - | formula | `controls.cpp:127`, stats |

63 sites: 26 define a rung property, 37 copy one or restate it.

### Properties defined more than once

- **MC-DPSK codewords per frame.** `ladderRungForId(ROBUST_LOW)` says 16-FSK cw = 3 (`connection_policy_selection.hpp:65-66`; ROBUST_MID, 16-FSK-F, is also 3 at `:70-71`). `recommendCWCount(MFSK16, R1_4, MC_DPSK)` says 4: it leaves the DBPSK/16-FSK-F branch (`connection_policy_timing.hpp:341-345`), goes to the per-rate table (`:329-330` → `waveform_selection.hpp:149`), and gets `kDefaultFixedFrameCodewords` = 4 (`frame_v2.hpp:1037`). Both values run in the same file: `monitor_station.cpp:199-201` falls back to 3, while `:414-416` falls back to `recommendCWCount` = 4. The same fallback at `connection_handlers.cpp:886`, `connection_rate.cpp:1602` and `station_action.cpp:103` would size a 16-FSK session at 4 where the responder's pick (`connection_handlers.cpp:719-720`) used 3. Two comments are also stale. `connection_policy_rungs.hpp:23-25` says the rungs "share ... codewords per frame" and that MC-DPSK frames are variable-length. `connection_policy_timing.hpp:337-339` says "variable LDPC frames". Data frames are fixed-length compact frames, and 16-FSK-F halves the air bits (`mcdpsk_frame.hpp:44-50`).
- **Code-rate value: 5 definitions.** `ldpc_rate_blocks.hpp:22-30` (exact) calls itself THE table. The others are `types.hpp:168-179` (0.667 / 0.333 / 0.833, unknown → 0.5), `waveform_selection.hpp:148-154` (exact, unknown → 0.25 via `:166-168`), `evm_rate_selector.hpp:201-210` (exact) and `link_abstraction.hpp:128-134` (unknown → 0.5). They disagree on rounding and on the unknown-rate fallback (0.5 vs 0.25).
- **Wideband cw per rung: one rule, two implementations.** The rule, ≈ 4 × bits per symbol, is written in the comments at `connection_policy_timing.hpp:347-372`. Wideband hard-codes it in two places: a per-rate table (`waveform_selection.hpp:150-154`: QPSK R1/4 → 4, other rates → 8) and a per-modulation if-chain (`connection_policy_timing.hpp:353-374`: 8PSK 12, 16QAM 16, 32/64QAM 16). Narrowband computes it by formula (`:380-386`). The per-rate table also gives every MC-DPSK rung its default cw (`:340-346` → `:324-333`).
- **"Enabled" set: 5 places.** (1) The wideband ladder's per-class columns (`waveform_selection.hpp:247-269`, read by `coherentRungLocallyEnabled :482-493`). This one gates the **500 Hz** session too: `latent_rate_controller.hpp:437` and the snaps at `waveform_selection.hpp:504,514` read only the wideband table. (2) `kNarrowCoherentLadder` (`:207-212`), the connect pick only. (3) `narrowRungCap` (`connection_policy_rungs.hpp:137-139`). (4) `latentConfiguredRungCeiling` (`latent_rate_controller.hpp:87-99`). (5) prx's narrowband plan (`main.cpp:691-697`: QPSK R1/4 plus the 4 ladder rows). Plan (5) misses the 16QAM-64QAM rungs that `narrowRungCap(steady)` commands, so prx does not try the rungs a steady 500 Hz session climbs to.
- **Narrowband top rung (8PSK R2/3): 5 places.** It is the first row of `kNarrowCoherentLadder` (`waveform_selection.hpp:209`), `narrowRungCap` (`connection_policy_rungs.hpp:138`), and literals at `connection_rate.cpp:671` (static_assert), `:704` and `:711`. The justifications contradict each other. `connection_rate.cpp:667-669` says "every rung above 8PSK R2/3 fails its measure_ack_fer run". `connection_policy_rungs.hpp:108-109` says "AWGN / ITU Good hold 16QAM R3/4 from ~9 dB and 32QAM R2/3 from ~12-14 dB in 500 Hz".
- **The SNR a rung needs: 6 tables on 5 scales** (see the per-rung table above).
  - Wideband ladder anchors: connect-selection SNR. Each cell can mean something different: FER ≤ 10 % plus margin (QPSK AWGN, `:255-257`), the throughput crossover (8PSK Good 17, `:253`), an extrapolation (16QAM R2/3 Good 26, `:251`), or "set above the neighbour so the pick does not change" (27 / 28 / 30 / 32, `:243-246`).
  - Narrowband ladder: in-band SNR at 10-18 % FER on Moderate.
  - Wideband latent θ: FER-50 on ITU Good, on an x scale whose "absolute scale is IRRELEVANT" (`latent_rate_controller.hpp:117-119`).
  - Narrowband latent θ: FER-50 on ITU Good.
  - EVM η: the DD-EVM reading at the AWGN FER-50 point.
  - MI gap: true per-carrier SNR.
  
  These tables put the rungs in different orders:
  - 8PSK R3/4 against 16QAM R1/2: wideband θ puts 16QAM R1/2 3.4 dB easier (13.7 vs 17.1). EVM puts it 0.85 dB harder (10.85 vs 10.0). Narrowband θ puts it 1.6 dB easier.
  - QPSK R3/4 against 8PSK R2/3 on Good: the ladder puts QPSK R3/4 3 dB harder (20 vs 17), so the ladder walk never reaches the QPSK R3/4 Good cell. Latent θ (12.3 vs 14.7) and EVM (6.65 vs 9.1) put it easier.
  - EVM η minus the MI-model SNR at P = 0.5 is not constant: +2.4 to +6.0 dB by rung. Not verified whether the DD-reading bias (`dd_evm_model.hpp`) accounts for this.
- **A rung threshold read as an absolute SNR.** `rateSwitchCarriesAnchor` (`connection_arq.cpp:19-26`) compares the narrowband latent θ, an ITU Good FER-50 point, with a 3.0 dB cold-acquisition floor in in-band SNR. The latent model says its θ scale is arbitrary (`latent_rate_controller.hpp:117-119`). Today the narrowband θ happens to be fitted on in-band dB, so the comparison holds only while the table keeps that scale.
- **Rung order ("speed"): 5 definitions.**
  - The canonical index, which claims to be "monotone in speed" (`waveform_selection.hpp:497-499`). It is not: idx 6 (8PSK R3/4, 2.25 information bits per carrier) sits below idx 7 (16QAM R1/2, 2.0). Both rungs are disabled.
  - The ladder walk order (`:247-269`).
  - `isFasterMode`, which uses raw bps (`connection_rate.cpp:21-29`).
  - The latent goodput geometry (`connection_rate.cpp:351-373`).
  - "Dense rung = idx ≥ 5" (`connection_policy_timing.hpp:300-301`).
- **MC-DPSK rung identity: 7 schemes.**
  - Array index 0..2 (`connection_policy_rungs.hpp:43-44`).
  - Session word 13..15 (`:84-97`).
  - `LadderRungId` 1..4 (`frame_v2.hpp:62-70`, 3 bits on the wire). STANDARD is the same profile as ROBUST (`connection_policy_selection.hpp:73-82`).
  - The Modulation enum.
  - `rungForMCDPSKConfig` (`connection_policy_selection.hpp:98-116`), which aliases DBPSK cw3 to ROBUST_MID.
  - `main.cpp:198-208` (a switch) and `main.cpp:662` (a literal list).
  - `tools/lowsnr_floor.cpp:249-253`.
- **Presets that share the ladder ids' names but not their profiles.** `mc_dpsk_presets::robust_low()` is DBPSK at sps 2048 (`multi_carrier_dpsk_config.hpp:129-136`); `LadderRungId::ROBUST_LOW` is 16-FSK at sps 1024 (`connection_policy_selection.hpp:63-71`). `robust_mid()` is DBPSK, while ROBUST_MID is 16-FSK-F. The decoder and encoder default to `level8()`, sps 512 (`streaming_decoder.hpp:1829`, `streaming_encoder.hpp:271`). That contradicts "every MC-DPSK rung runs at ONE baud (sps=1024)" (`connection_policy_selection.hpp:57-62`).
- **The MC-DPSK data rung at connect.** `recommendDataMode` says "MC-DPSK always DQPSK R1/4" (`waveform_selection.hpp:678-683`). `selectLadderRung` picks 16-FSK, 16-FSK-F or DQPSK (`connection_policy_selection.hpp:155-226`). `recommendWaveformAndRate` reports MC-DPSK as R1/4 at 375 bps (`waveform_selection.hpp:630-633`).
- **The DBPSK → DQPSK step margin.** It is 6.02 dB at `connection_policy_rungs.hpp:58,63`, and +2.5 dB geometry with +1.0 dB used at `connection_policy_selection.hpp:173-195`.
- **The control rung (QPSK R1/4, 1 codeword) is hard-coded at 12 sites (#52).** `OFDMControlProfile`'s default member is DQPSK (`streaming_control_profile.hpp:11`).
- **Raw bit rate per rung: 6 formulas.**
  - `estimateWideOFDMRawBps` (`waveform_selection.hpp:535-547`), on 1152-sample symbols (`:136`, LONG CP). Production uses the MEDIUM CP (`measure_ack_fer.cpp:389-395`, `types.hpp:218`). `:640` calls it with DQPSK, so it prices the differential pilot grid (sp10, `ofdm_link_adaptation.hpp:109-116`).
  - `estimatedBitrateBpsForMode` (hard-coded values, `waveform_selection.hpp:710-727`).
  - `ModemConfig::getTheoreticalThroughput` (`types.hpp:289-292`).
  - `modem_engine.cpp:1021-1026`.
  - `link_abstraction.hpp:116-136`.
  - `gui_qso_scenario.sh:259-265`, with its own pilot table (`:229`: R1/2 and R2/3 at sp5 where the code uses sp8).
- **Names and parsers.** `modulationToString` names QAM8 "8PSK" (`types.hpp:135`); `modem_mode.cpp:23` names it "8QAM". `controls.cpp:14-24` and `status.cpp:33-39` show "Unknown" / "---" for 8PSK, 32QAM and 16-FSK. There are 6 parsers (#56) with different coverage. `link_abstraction`'s calibration CSV cannot hold 32QAM or 64QAM. `cli_enums` cannot parse R5/6, which the env force accepts. `main.cpp:192-194` refuses `ptx -m 64qam`, though `isOfdmCarriedModulation` carries it.
- **Tools that re-list rungs.**
  - `latent_anchor_fit.py:31-34` keeps 16QAM R3/4 θ at 22.0 (the LDPC fit); the C++ uses 19.5 (turbo, `latent_rate_controller.hpp:186`).
  - Its `ENABLED` list (`:30`) omits 16QAM R3/4, 32QAM and 64QAM.
  - `peak_control_measure.cpp:179-185` omits 64QAM.
  - `main.cpp:553-560` lists the disabled rungs, while its comment says "the ones the auto ladder can command".

### Disagreements (other)

- **A6, escape: verified.**
  - The QAM16/QAM8 exit handles only those two modulations (`connection_rate.cpp:85-86`).
  - 32QAM and 64QAM fall through to `moreRobustOfdmCodeRate` (`:157`, `waveform_selection.hpp:526-533`), which keeps the modulation (`connection_rate.cpp:166`). 32QAM R2/3 → 32QAM R1/2 and 64QAM R2/3 → 64QAM R1/2: `coherentRungIndexFor` returns None for both (`waveform_selection.hpp:352-354`). 64QAM R3/4 → R2/3 is valid.
  - The QAM16 escape's intended "mid-rung" landing, 16QAM R1/2 (`connection_rate.cpp:97-104`), is a fully disabled rung (`waveform_selection.hpp:254`). The snap at `connection_rate.cpp:109` silently turns it into 8PSK R2/3, so the comment and the log intent are wrong.
  - Not verified: what `requestModeChange` does with an off-ladder pair.
- **A6, latent grid: verified.**
  - The grid tops out at 25.0 dB: `kBins` 61, `kBinLo` -5, `kBinStep` 0.5 (`latent_rate_controller.hpp:296-298`).
  - θ(64QAM R3/4) is 25.7 (`:191`). Its seed, θ + ln 9 / 0.41 = 31.1 (`:208-211`), lies outside the grid.
  - At the grid top (x = 25), my arithmetic gives P(64QAM R3/4) = 0.43, P(64QAM R2/3) = 0.55, P(32QAM R2/3) = 0.75. So the latent argmax cannot credit 64QAM R3/4, and per bit 64QAM R2/3 does not beat 32QAM there either (0.55 × 6/5 < 0.75); the geometry pricing is not verified.
  - Narrowband: θ 22.0 + ln 9 / 0.29 = 29.6, also outside the grid.
  - Only the EVM selector (η 17.95) can lift to these rungs.
- **A6, failed startup probe: verified.** It caps the QSO at QPSK R1/2 (`connection_rate.cpp:516-521`). The flag clears only on an operator pin (`:563`) or at the QSO reset (`:2161`). The cap applies after the EVM climb logic.
- **`ULTRA_MAX_OFDM_RATE` has two meanings.**
  - The entry cap (`connection_handlers.cpp:626-631`) caps the rate and keeps the modulation, so 8PSK R2/3 under cap R1/2 becomes 8PSK R1/2, which is not a rung. `capRxAuthorityInitialRung` then passes it unchanged: `idx == kRungIdxNone` returns the input (`waveform_selection.hpp:476`).
  - The latent ceiling (`latent_rate_controller.hpp:87-99`) maps the knob to the QPSK rung of that rate, which excludes every 8PSK..64QAM rung.
- **The rung on the wire (for quantity 8).**
  - CONNECT_ACK and MODE_CHANGE pack cw as `& 0x0F` (`frame_v2.hpp:75,84`). cw 16 (16/32/64QAM wideband, 64QAM narrowband) aliases to 0, which means "absent", and is re-derived by `recommendCWCount` (`connection_handlers.cpp:884-886`, `connection_rate.cpp:1600-1602`). It is consistent only while the sender's cw equals that baseline.
  - The tone CONNECT_ACK packs cw−1 (`connect_ack_tone.hpp:71,103`), so 16 survives there.
  - The tone CONNECT_ACK accepts rates up to R7/8 (`connect_ack_tone.hpp:99-100`); `isWireDataMode` refuses R1/3 and R7/8 (`frame_v2.hpp:853-855`).
- **Stale defaults.** Several config structs default to DQPSK at sp10 or sp2 (#54). The OFDM band carries no DQPSK, and no rung has sp10. Not verified whether any default reaches the air before the session config overwrites it.
- **Geometry constants defined twice (for the timing home).** 59 carriers at `waveform_selection.hpp:137` and `connection_policy_timing.hpp:38`. Symbol length 1152 at `waveform_selection.hpp:136` and `connection_policy_timing.hpp:30`, both LONG CP, while production runs MEDIUM.

### Proposed single home

`src/protocol/rung.hpp` (pure, header-only, no env reads): one record per rung, one index, the values above moved unchanged.

```cpp
namespace ultra::rung {
enum class Id : uint8_t { None = 0, QpskR14 = 1, /* ... */ Qam64R34 = 12, Mfsk16 = 13, Mfsk16F = 14, Dqpsk = 15 };  // == the 4-bit session rung word
enum class Family : uint8_t { OfdmCoherent, McDpsk };
struct Threshold { float db; Scale scale; const char* provenance; };   // Scale from the SNR-scales home
struct Rung {
  Id id; Family family; Modulation mod; CodeRate rate; const char* name;     // one name, one parser
  int pilot_spacing;                      // OFDM grid (5 / 8)
  int cw_wide, cw_narrow, cw_mcdpsk;      // baseline frame size (frame-duration rule computed, not typed)
  bool enabled_wide[kClasses]; bool enabled_narrow;                         // one enabled set per geometry
  Threshold connect_anchor[kClasses], connect_narrow;                       // connect-time pick
  float latent_theta_wide, latent_theta_narrow; float evm_eta_db; double mi_gap_bits;
};
inline constexpr std::array<Rung, 15> kRungs = { /* ... */ };
const Rung& get(Id); std::optional<Id> idFor(Modulation, CodeRate);
double codeRate(CodeRate);                 // = ldpc_rate_blocks info/24, the only rate value
Id below(Id, Geometry); Id above(Id, Geometry); Id moreRobust(Id, Geometry);  // enabled-only, never off-ladder
Id cap(Id, Id ceiling); uint8_t word(Id, bool startup_probe); std::optional<Id> fromWord(uint8_t);
}
```

Sites that become callers:
- The ladders become views over `kRungs`: `selectCoherentOFDM` and `selectNarrowCoherentOFDM` read `connect_anchor`.
- `latent_rate_controller.hpp` reads θ. `evm_rate_selector.hpp` reads η, the MI gap and `codeRate`.
- `connection_policy_rungs.hpp` keeps the MC-DPSK controller and margins, keyed by `Id`.
- `recommendCWCount` keeps the coherence walk and reads the `cw_*` baselines.
- `recommendedPilotSpacing` becomes `get(id).pilot_spacing`; the differential branch is deleted.
- The escape and `ULTRA_MAX_OFDM_RATE` use `moreRobust` / `cap`.
- Peak-control headroom reads η.
- prx, `peak_control_measure`, `lowsnr_floor`, the GUI widgets and the parsers iterate `kRungs`.
- `gui_qso_scenario.sh` and `latent_anchor_fit.py` read a `ultra rungs --csv` dump instead of their own tables.

Sites deleted:
- `kOFDMCodeRateDescriptors`, `getCodeRateValue`'s rounded values, `exactCodeRate`, `link_abstraction::bitsPerCarrier`.
- The `coherentRungIndexFor` / `coherentRungFromIndex` switch pair.
- `latentThetaForRung`, `latentNarrowThetaForRung`, `evmDecodeThresholdDb`, `miCodeGapBits`.
- `frameModSlot` (use `effective_snr::indexOf`).
- `kMcDpskRungModulations`, `mcDpskRungIndexFor`, `encodeMcDpskRungCommand` / `decodeMcDpskRungCommand` / `decodeOfdmRungCommand`, and the 10 hand-written word split/join sites.
- `rungForMCDPSKConfig`, `LadderRungId::STANDARD`, `mc_dpsk_presets::robust_low` / `robust_mid` / `level8` as data profiles.
- `estimatedBitrateBpsForMode`'s hard-coded values, `isOfdmDataModulation`, the 4 name switches.
- The `kRungIdxQam8R23` literals in `narrowRungCap` and `connection_rate.cpp:671,704,711`.
- The stale DQPSK / sp10 defaults.

KEEP:
- The measured numbers, moved as-is with their provenance comments.
- The coherence-time cw walk; it belongs to the timing home.
- Constellation geometry (`constellation_map.hpp`, `dd_evm_model.hpp`) stays per modulation, not per rung.
- `LadderRungId` stays as a waveform-level id until the wire home replaces it.

### Not verified

- The behaviour of `requestModeChange` / the descriptor commit on an off-ladder pair (32QAM R1/2, 8PSK R1/2).
- Whether any DQPSK / sp10 default config (#54) reaches the air.
- Whether the EVM-η vs MI-SNR offset (+2.4 to +6.0 dB) is fully explained by the DD-reading model. I did not run `dd_evm::expectedReadingDb`.
- The latent goodput comparison at x = 25 used equal frames per cycle, not the real `RungGeometry`.
- The callers of `sameGridLowerRates` were not enumerated.

## 7. Fading / channel classification

Real count: **5 fading-index estimators**, **3 Doppler estimators**, **8 classifiers / class mappings**, **4 aggregators**
of the same per-frame readings, **2 wire quantizations**, and **8 design-channel constants** scattered over 6 files.
"2 classifiers" covers only the fading index and the Doppler-coherence verdict.

### Sites

**Fading-index estimators (F-E)**

| # | file:line | kind | statistic | inputs | scale | consumers |
|---|---|---|---|---|---|---|
| FE1 | src/ofdm/fading_index.hpp:83-149; computed channel_equalizer_lts.cpp:858-880 | estimate | lag-1 cross-carrier power autocovariance / m^2, index = sqrt(c)/2; blind to flat fading (:45-49) | LTS carrier powers, LTS-pair noise s2 | power CV / 2 | `last_fading_index` (logs), FE2 |
| FE2 | fading_index.hpp:152-228; owned streaming_decoder.hpp:2071-2078; streaming_sync_acquisition.cpp:151-178 | estimate+pool | `SessionIndex`: static-profile-normalized FE1, inverse-variance pool over a horizon, published only if it resolves 0.13 at z = 1.645 | FE1 readings, time = sample count / tone-ACK kSampleRate (:165-166) | same | `lts_fading_index` -> `noteFadingIndex` (streaming_ofdm_decode.cpp:2731-2734; streaming_burst_interleave.cpp:916) -> Connection |
| FE3 | src/ofdm/channel_equalizer_pilot.cpp:405-432 | estimate | pilot `freq_cv + temporal_cv` (noise-corrected) | pilot magnitudes over the frame | amplitude CV | overwrites `last_fading_index` :764 (logs only, demodulator_impl.hpp:135-137); `pilot_temporal_cv` -> within-frame steadiness (connection_rate.cpp:320-330), streaming_ofdm_decode.cpp:60-81 |
| FE4 | src/psk/multi_carrier_dpsk_demodulator.hpp:142-147; multi_carrier_dpsk.cpp:188-207, 1423-1491, 1990-2023 | estimate | DPSK: raw magnitude CV across carriers (no noise correction) + temporal power-CV/2 (noise bins, or decided-differential s2) | DPSK symbols | sum of amplitude CV + power CV / 2 | MCDPSKWaveform::getFadingIndex (mc_dpsk_waveform.cpp:404-412) -> `noteFadingIndex` |
| FE5 | multi_carrier_dpsk.cpp:768-825; mc_dpsk_waveform.cpp:266, 277-278, 407-408 | estimate | 16-FSK: noise-corrected per-tone power CV/2 (encoded as amplitudes 1 +- cv/2) + temporal power-CV/2 | decided tone energies | power CV / 2 | as FE4 (override for M-FSK frames) |

**Doppler estimators (F-D)**

| # | file:line | model | output | consumers |
|---|---|---|---|---|
| FD1 | src/ofdm/doppler_coherence_estimator.hpp:65-106 | lag-1 normalized |H|^2 autocovariance over snapshot INDEX, cumulative mean | score; valid after 24 readings | Wiener override (streaming_sync_acquisition.cpp:213-226); Connection (protocol_engine.cpp:1418-1422); GUI (app.cpp:4015-4025) |
| FD2 | doppler_coherence_estimator.hpp:119-129 | Gaussian A(tau) = exp(-4 pi^2 sigma^2 tau^2) at a fixed 1.6 s cadence (:155) | Doppler sigma Hz | `retxTroughDopplerHz` (connection_policy_arq.hpp:278-283) <- connection_rate.cpp:1414-1424; connection_session.cpp:848-915 |
| FD3 | src/ofdm/channel_equalizer_pilot.cpp:172-189 | Jakes J0 inversion of the pilot lag correlation, x2 margin, clamped [0.1, 1] Hz | per-frame Doppler prior | Wiener time correlation (:245-252; wiener_interpolator.hpp:78-86) |

**Classifiers / class mappings (F-C)**

| # | file:line | inputs -> classes | thresholds | consumers |
|---|---|---|---|---|
| FC1 | src/protocol/waveform_selection.hpp:98, 103, 117-122 | index -> `FadingClass` AWGN/GOOD/MODERATE | 0.13 / 0.76 | selectCoherentOFDM :286 |
| FC2 | src/protocol/connection_policy_channel.hpp:32-48 | index -> `ChannelClassification` + `fadingLabel` (same thresholds, 2nd enum) | 0.13 / 0.76 | connection_policy_selection.hpp:233, 273; connection_handlers.cpp:572, 1761, 1775; app.cpp:265-268 |
| FC3 | inline ternaries: waveform_selection.hpp:112-113, 601, 626-627; connection_policy_channel.hpp:27-28 (`designDopplerForFadingIndex`), :109-110 (`isNearAwgnOFDM`); tone_ack_staircase.hpp:102; app.cpp:271-280 | index -> floor / Doppler / AWGN flag / label | 0.13 / 0.76 (+ 25 dB) | entry floors, follow floors, CW count, tone ACK symbol length, GUI |
| FC4 | connection_policy_channel.hpp:61-64, 92-107 | `coherenceAdjustedFadingIndex`: index + FD1 score -> representative index 0.40 / 0.85 | score 0.45 / 0.30 | connection_handlers.cpp:519, 1351, 1764; connection_rate.cpp:799, 849, 1936; connection_follow.cpp:284, 413; connection_policy_arq.hpp:282-283 |
| FC5 | connection_policy_connect_snr.hpp:318-326 | entry shrink: pooled index - 0.129/sqrt(N) -> `fadingIndexClassInput` | sigma 0.129 | connection_handlers.cpp:477, 1701 |
| FC6 | src/ofdm/frequency_selectivity.hpp:243-268 | LTS ripple sign at two lags -> FLAT_OR_GOOD/GOOD/MODERATE/POOR | confidence test | per-frame Wiener delay prior 1 ms vs 2 ms (channel_equalizer_lts.cpp:816-825) |
| FC7 | src/protocol/evm_rate_selector.hpp:375-; connection_policy_rungs.hpp:150-166; connection_rate.cpp:691-702 | steady channel: EVM spread over 3 groups + pilot temporal CV <= 0.109 | 5 sigma, 1 dB dip | narrowband rung cap (connection_rate.cpp:702) |
| FC8 | connection_rate.cpp:276 -> evm_rate_selector.hpp:239-243 | "flat fading link" = the 500 Hz waveform (not measured) | - | demotion readiness, flatFadingRungCommand (connection_rate.cpp:675-679) |
| FC9 | src/gui/modem/streaming_ofdm_decode.cpp:60-81 | static selectivity vs timing artifact (pilot freq CV / temporal CV / symbol-mean CV) | 24 samples, 0.12, 1.5, 0.08 | which frame's index is noted (streaming_ofdm_decode.cpp:2722-2734) |

**Aggregators (F-A)**: FE2 `SessionIndex` (inverse variance + resolve test); `ConnectSnrPool` clustered mean
(connection_policy_connect_snr.hpp:156-200; mixes MCDPSK_IN_BAND and OFDM_BROADBAND sources, :99-100);
`ToneAckStaircase` median of 5 (tone_ack_staircase.hpp:41, 85-97); `Connection::fading_index_` = last reading
(connection.hpp:728-731), fed by `StreamingDecoder::last_fading_index_` (streaming_decoder.hpp:2045-2056).

**Wire**: frame_v2.hpp:388-401 (one byte, 0.01 step, 0..2.54); connect_ack_tone.hpp:29, 61, 75-80, 109-110 (3 bits, 0.2 step, 0..1.2).

**Design-channel constants**: kGoodHFDesignDopplerHz 0.1 / kModerateHFDesignDopplerHz 0.5 / Clarke 0.423
(connection_policy_channel.hpp:20-30); kDesignDopplerSpreadHz 1.0 (lts_cfo_update.hpp:119-120); kRobustDopplerHz 1.0 /
kRobustDelaySpreadS 2 ms (channel_equalizer_pilot.cpp:36-37); kDesignMaxDelaySpreadS 2 ms (signal_policy.hpp:53);
Wiener 0.1 Hz / 1 ms literals (streaming_sync_acquisition.cpp:226; channel_equalizer_lts.cpp:824; demodulator_impl.hpp:195).

### Disagreements
- **G1 One threshold, three statistics.** kFadingAwgnMax 0.13 (waveform_selection.hpp:98) classes the OFDM index (FE1/FE2, power CV/2 from a lag-1 covariance), the DPSK index (FE4: raw, not noise-corrected, amplitude CV plus temporal power CV/2) and the 16-FSK index (FE5: both parts noise-corrected power CV/2). Its own calibration note (waveform_selection.hpp:95-97) records MC-DPSK reading AWGN as 0.15 at -6 dB, above the boundary, so it classes as fading. `ConnectSnrPool` averages readings from both scales into one mean (connection_policy_connect_snr.hpp:99-100, 156-200).
- **G2 Flat fading.** The OFDM index is blind to flat fading by construction (fading_index.hpp:45-49); the MC-DPSK index includes it through its temporal term. One 500 Hz flat-fading channel therefore reads AWGN on OFDM_NARROW and fading on MC-DPSK. `Connection::fading_index_` (connection.hpp:1041) holds whichever decoder reported last.
- **G3 The class mapping is written three times** (FC1 `FadingClass`, FC2 `ChannelClassification`/`fadingLabel`, FC3 ternaries) with two enums for the same three classes. Callers disagree about input: entry, rate and CW count pass the coherence-adjusted index (FC4), FC1's `selectCoherentOFDM`/`recommendWaveformAndRate` take whatever is passed, the staircase uses its own median (FC3, tone_ack_staircase.hpp:102) and forces AWGN for an MCDPSK_IN_BAND source (:104-105), and the GUI uses `fadingIndexClassInput` (app.cpp:265-268).
- **G4 Three Doppler models.** FD3 and the Wiener use Jakes J0 (channel_equalizer_pilot.cpp:180-186; wiener_interpolator.hpp:78-86). FD2 uses a Gaussian spectrum with RMS sigma (doppler_coherence_estimator.hpp:122-128). Coherence time uses Clarke 0.423/f_max (connection_policy_channel.hpp:30, 113-118). `retxTroughDopplerHz` passes FD2's Gaussian sigma into Clarke's f_max formula (connection_policy_arq.hpp:278-283; connection_session.cpp:848-915); the ITU spread is 2 sigma, so this is a scale mismatch of about 2x. The CW count uses the class's design Doppler instead of the measurement (connection_policy_timing.hpp:428-430). Design Doppler appears as 0.1/0.5 Hz (connection), 1 Hz spread (lts_cfo) and 1 Hz robust (Wiener).
- **G5 The coherence verdict's lag is a snapshot index** with a fixed 1.6 s cadence assumption (doppler_coherence_estimator.hpp:30-32, 155). Wideband rungs and 500 Hz frames (about 4.6 s, connection_policy_rungs.hpp:140-141) give different lags against the same thresholds 0.45 / 0.30. FE2 uses real time (streaming_sync_acquisition.cpp:165-166), with the sample rate borrowed from the tone-ACK module. FD1 is fed only from OFDM frames (streaming_sync_acquisition.cpp:113), so an MC-DPSK session can never be classed Moderate.
- **G6 Two Good/Moderate classifiers on the same frames, never reconciled.** FC6 (per-frame LTS selectivity) sets the Wiener delay prior (channel_equalizer_lts.cpp:816-825), while waveform_selection.hpp:83-88 states no index separates Good from Moderate and gives that verdict to FD1. The comment at demodulator_impl.hpp:148-152 ("not consumed by any decision yet") is stale. doppler_coherence_estimator.hpp:28 ("never alters ... any decode decision") is also stale: its verdict sets the Wiener override (streaming_sync_acquisition.cpp:226).
- **G7 "Steady/flat" has two meanings.** FC8 equates flat fading with the 500 Hz waveform (connection_rate.cpp:276). FC7 measures steadiness from EVM spread and pilot temporal CV. Neither consults FD1/FD2.
- **G8 Four aggregators of the same readings with different rules** (F-A): inverse variance with a resolve test, clustered mean (with clusters sized from the class-derived coherence time, connection_policy_connect_snr.hpp:44, circular), median of 5, last value.
- **G9 Wire quantization differs.** The tone CONNECT_ACK's 0.2 step (connect_ack_tone.hpp:61, 75-80) rounds an AWGN reading of 0.10-0.13 to 0.2, which is fading; the frame path keeps 0.01 (frame_v2.hpp:388-401). The peer value goes to `notifyDataModeChanged` (connection_handlers.cpp:855-936, 1128).
- **G10 Stale calibration.** The entry shrink sigma 0.129 (connection_policy_connect_snr.hpp:306-326) was measured for the July estimator at the old Good/Moderate boundary and now shrinks toward the 0.13 AWGN boundary. connection.hpp:725-727 still cites "the 0.65 class boundary".

### Proposed single home
`src/channel/channel_state.hpp/.cpp`: one per receive path. It owns the design-channel table (ITU-R F.1487 numbers, one copy, one Doppler spectrum model), one fading statistic, the Doppler estimate with real timestamps, and the class. The class is the output; no consumer re-thresholds a float.
```cpp
namespace ultra::channel {
struct Design { static constexpr double kMaxDelayS = 2e-3, kGoodSigmaHz = .., kModerateSigmaHz = ..; };
double timeCorrelation(double tau_s, double doppler_sigma_hz);   // Wiener, FD1, coherence time share it
double coherenceTimeS(double doppler_sigma_hz);
enum class Class : uint8_t { Unknown, Awgn, Good, Moderate };
struct FadingReading { double c, var; double t_s; enum Src { OfdmLts, DpskCarriers, MfskTones } src; };
class ChannelState {
 public:
  void addFrequencyReading(const FadingReading&);       // one scale: power CV^2 / 4, noise-corrected
  void addTemporalSnapshot(double abs_h2, double t_s);  // real timestamps (sample clock)
  Class cls() const;  float fadingIndex() const;  float dopplerSigmaHz() const;  bool steady() const;
  double wienerDelayPriorS() const;  double wienerDopplerPriorHz() const;
  static const char* name(Class);  static uint8_t wire(Class);  // carry the class, not a quantized float
};
}
```
- **Callers:** Connection (replaces `fading_index_`, `coherence_score_/valid_/doppler_hz_`, FC4, FC5), waveform_selection / connection_policy (take `Class`), the Wiener interpolator (priors), the tone-ACK staircase, the GUI label, ConnectSnrPool (pools readings through ChannelState).
- **Deleted:** FC2 (the second enum and `fadingLabel`), FC3 ternaries, `fadingIndexClassInput` / `coherenceAdjustedFadingIndex` / the representative indices 0.40 / 0.85, `designDopplerForFadingIndex`, the DPSK raw frequency CV in FE4, FE3's index (logs only), the coherence area (logged only), `kNominalCadenceS`, the staircase's private median, the 0.2-step tone quantization, and the scattered design-Doppler and delay literals.

### Not verified
- The size of G4's sigma vs f_max error on real retransmit pacing; it comes from reading the formulas.
- Whether G2 changes any decision on a real 500 Hz session (the narrow ladder has one column, but the follow and tone staircase read the index).
- Whether any decision reads the peer's fading index (G9) beyond display and `notifyDataModeChanged`.
- FC7's EVM-spread loop was read only to line 389 (evm_rate_selector.hpp:375-389).

### Dependencies on other homes
- **Clocks (9):** FE2 time base, FD1/FD2 lags and the CFO step confirmation all need one sample clock.
- **Noise floor (2):** FE1 s2, FE4/FE5 noise models, and the LTS residual sigma all consume noise estimates. The LTS-pair noise (channel_equalizer_lts.cpp:858-874) is one more noise estimator for quantity 2.
- **SNR (1):** cross-references only.
- **Wire (8):** the tone ACK payload, fading quantization, and descriptor address.
- **Plan item 2, link identity:** both homes are per receiver x sender, so they need the sender's address on every frame.

## 8. Wire layouts

Source: `.claude/worktrees/land-d` at 68bc2147. Every file:line below comes from a `grep -n` / `sed -n` run on that tree.

**File count.** The claim "bit layouts live in 10 or more files" is understated:
- **19 files define an air layout** (field offsets, widths, codecs): `src/protocol/{frame_v2.hpp, frame_v2.cpp, ofdm_data_frame.hpp, ofdm_data_frame.cpp, mcdpsk_frame.hpp, mcdpsk_frame.cpp, descriptor_window_anchor.hpp, connect_ack_tone.hpp, file_transfer.hpp, file_transfer.cpp, selective_repeat_arq_policy.hpp, waveform_selection.hpp, connection_policy_rungs.hpp}`, `src/waveform/tone_burst_ack/{tone_burst_constants.hpp, tone_burst_payload.hpp, tone_burst_payload.cpp}`, `src/fec/{turbo_codec.cpp, crc32c.hpp}`, `include/ultra/types.hpp`. The last one matters because the `Modulation` and `CodeRate` enum values are themselves the wire values.
- **18 more files hand-code offsets, masks or CRC spans of those layouts**: `src/protocol/{selective_repeat_arq.cpp, connection.cpp, connection_data.cpp, connection_handlers.cpp, connection_arq.cpp, connection_follow.cpp, connection_rate.cpp, protocol_engine.cpp, engine_trace.cpp}`, `src/gui/modem/{streaming_encoder.cpp, handshake_mfsk.hpp, streaming_frame_policy.hpp, streaming_decode_internal.hpp, streaming_ofdm_decode.cpp, streaming_mcdpsk_decode.cpp, monitor_traffic.cpp}`, `tools/{mcdpsk_seed_junk.cpp, measure_ack_staircase.cpp}`.
- **Total: 37 distinct files.**
- The 648-bit air block is also restated as its own constant in 10 places (Disagreement D15).

**Layout count:** 19 live layouts, counting the per-type payloads, plus 5 dead layouts that are still compiled.

### Layouts

Notation: `[a-b]` is a byte range; `bN` is a bit, LSB-first inside the word unless stated. "Pack" means the serializer and "parse" the deserializer.

| # | Layout | Fields (offset:width) | Length / CRC / whitening | Pack | Parse | Other hand-coded sites |
|---|---|---|---|---|---|---|
| 1 | **v2 control header** (every control frame) | [0-1] magic 0x554C; [2] type; [3] flags (see #19); [4-5] seq BE; [6-8] src hash24; [9-11] dst hash24; [12-17] payload 6 B; [18-19] CRC | 20 B (`ControlFrame::SIZE`, frame_v2.hpp:470). CRC-16-CCITT, init 0xFFFF, over bytes 0-17 (frame_v2.cpp:328-341, 831-834). On OFDM only, the frame is XOR'd with `kControlFrameWhitening` (frame_v2.hpp:943-945) before one R1/4 LDPC codeword (streaming_encoder.cpp:1157-1159). MC-DPSK control frames are not whitened (streaming_encoder.cpp:1131). | frame_v2.cpp:801-837 | frame_v2.cpp:839-891 (`ControlFrame::deserialize`); frame_v2.cpp:1575-1630 (`parseHeader`, a second full copy of the offsets); frame_v2.hpp:969-980 (unwhiten) | magic literal 0x55/0x4C: streaming_ofdm_decode.cpp:991, 1106, 1123-1124, 2240, 2401, 3221, 3263, 3517; streaming_mcdpsk_decode.cpp:104, 1332. Magic via `MAGIC_V2`: connection_arq.cpp:394, 411; selective_repeat_arq.cpp:576-577; protocol_engine.cpp:864-870. Type byte `[2]`: streaming_encoder.cpp:44, 58, 342, 368, 1069, 1101, 1130, 1149; streaming_frame_policy.hpp:153; connection.cpp:21, 43; streaming_ofdm_decode.cpp:3150. CRC bytes `[18-19]`, span 18: streaming_mcdpsk_decode.cpp:1493-1498 |
| 2 | **ACK / SACK / NACK** payload (`NackPayload`) | [12-13] frame_seq BE (a copy of the header seq); [14-17] bitmap BE32: b0-15 window, b16-17 move-epoch echo, b24-31 must stay 0 (legacy 8-bit shim) | Plain ACK: zero payload (frame_v2.cpp:437-446). A SACK is `makeNack` with the type overwritten to ACK (selective_repeat_arq.cpp:1865-1869, 1692-1693). Flags FINAL / TURN_REQUEST (:1870-1874). | frame_v2.cpp:1357-1367; epoch bits: selective_repeat_arq.cpp:1861-1862, 1687-1688 | frame_v2.cpp:1369-1376; selective_repeat_arq_policy.hpp:30-44 (`decodeSackBitmap` + legacy shim); selective_repeat_arq.cpp:956-963 (strips the epoch) | epoch position `<<16` / `>>16` and `0x3u` are literals at three sites (selective_repeat_arq.cpp:962, 1688, 1862) |
| 3 | **MODE_CHANGE** payload | [0] Modulation; [1] CodeRate; [2] SNR byte (0.25 dB steps from -20 dB); [3] reason; [4] fading byte (0.01 steps; 0 = unknown); [5] `cw & 0x0F` \| LadderRungId<<4 | in #1 | frame_v2.cpp:718-736; frame_v2.hpp:72-81 (`packCWCountAndRung`); SNR codec frame_v2.hpp:373-381; fading codec frame_v2.hpp:388-401 | frame_v2.hpp:547-557; validation frame_v2.cpp:870-873 | — |
| 4 | **BURST_HEADER** (burst descriptor) | header seq = window anchor (b15 present, b13-14 epoch, b0-12 tx base mod 8192); src = dst = `hashCallsign("")`; [0] group_size; [1] cw_per_frame (1..16); [2] Modulation; [3] CodeRate; [4] flags (b1 carrier-LDPC, b3 full anchor, b0 and b2 reserved); [5] = 27 literal | in #1, whitened. Known bits (INV-DESC-KNOWN-001): bytes 0-3 and 6-11 (80 bits) plus 2 codeword pad bits = **82**, confirmed at frame_v2.cpp:1559-1569 | frame_v2.cpp:540-558; caller streaming_encoder.cpp:750-756; flags streaming_frame_policy.hpp:134-145; anchor descriptor_window_anchor.hpp `pack` via connection_follow.cpp:531 | frame_v2.hpp:581-591; range checks frame_v2.cpp:874-885; streaming_ofdm_decode.cpp:1304-1386 (applies it; `descriptor_window_anchor::unpack(hdr.seq)` at :1384); known-bit decode frame_v2.cpp:1548-1573 and streaming_ofdm_decode.cpp:228-241 | the known-bit byte list {0,1,2,3,6..11} is hand-coded at frame_v2.cpp:1559; `payload[5]=27` at frame_v2.cpp:556 restates `ldpc_rate_blocks::kLiftingZ` (ldpc_rate_blocks.hpp:15) |
| 5 | **DISCONNECT / close ACK** | seq = 0xFFFF (`DISCONNECT_SEQ`, frame_v2.hpp:1064); flags STATION_ID; [12-17] call48 (9 base-38 digits, BE) or the long-callsign marker 38^9 | in #1 | frame_v2.cpp:626-635 (`stampStationId`), 684-699 | frame_v2.cpp:448-452 (`isDisconnectAck`), 470-477, 668-682 | — |
| 6 | **IDENT** | call64 spread over seq [4-5] (its bytes 0-1) and payload [12-17] (its bytes 2-7); flags STATION_ID | in #1 | frame_v2.cpp:701-716 | frame_v2.cpp:454-469 (`stationIdOf`) | — |
| 7 | **FILE_CANCEL / TURNOVER / TURN_REQUEST** | FILE_CANCEL [12] transfer id; the others carry a zero payload | in #1 | frame_v2.cpp:505-538 | frame_v2.hpp:491 | — |
| 8 | **v2 DATA frame**. On air only as the OFDM burst-pad frame (dst hash of "ULPAD", seq 0xFFFE, frame_v2.hpp:170-171) and as DATA outside a session (`ultra ptx`). It is also the internal currency between protocol and modem. | [0-1] magic; [2] type 0x30-0x33; [3] flags; [4-5] seq; [6-8] src; [9-11] dst; [12] TOTAL_CW; [13-14] LEN; [15-16] header CRC over 0-14; payload; 2-byte frame CRC | 17 B header + LEN + 2 (frame_v2.hpp:598-599). Carried in one turbo codeword with a plain (unseeded) CRC-32C. Pad payload is xorshift32 seeded 0xA5C35A7D, with byte 0 = 0x7F (connection_arq.cpp:42-64). | frame_v2.cpp:955-1007 | frame_v2.cpp:1009-1061; frame_v2.cpp:1575-1630 (`parseHeader`) | TOTAL_CW `[12]`: streaming_encoder.cpp:567-573, 1171-1175, 1186. Rewrite plus CRC recompute: engine_trace.cpp:252-268 |
| 9 | **ConnectFrame** (CONNECT / CONNECT_ACK / CONNECT_NAK) | v2 DATA header with TOTAL_CW = `kConnectFrameCodewords`, LEN = 15. Payload: [17-24] call64; [25] caps (CONNECT: ModeCapabilities, b7 = PHY_MASK_V1) or fading byte (CONNECT_ACK); [26] waveform (0xFF = auto); [27] Modulation; [28] CodeRate; [29] SNR byte; [30] `cw & 0x0F` \| rung<<4 \| PHY_MASK_V1<<7 (CONNECT_ACK only); [31] TX release in 10 ms units. Flags: b7 CONNECT_TONE_ACK_OK (CONNECT), b6 CONNECT_FORCED_PROFILE (CONNECT_ACK) | **34 B** = 17 + 15 + 2 (static_asserts at frame_v2.hpp:1042-1045). LDPC fixed frame: R1/4 × 2 CW, frame-interleaved (DBPSK); or R1/2 × 1 CW (16-FSK, or the fast DBPSK first CONNECT). Fixed PRBS pad (frame_v2.cpp:1643-1666). | frame_v2.cpp:1184-1243 | frame_v2.cpp:1245-1322 | byte 12 rewritten and both CRCs recomputed by hand, twice: streaming_encoder.cpp:1076-1085 (to 2 CW) and handshake_mfsk.hpp:45-58 (to 1 CW). ConnectFrame::serialize hard-codes 2 at frame_v2.cpp:1209. The M-FSK signature learner synthesizes frames at handshake_mfsk.hpp:147-213 |
| 10 | **Tone ACK payload** | b0-5 group_seq; b6-21 frame_mask; b22-24 rate_hint; b25 type; b26-37 CRC-12; b38-39 drive advisory; b40-41 move epoch; b42-43 rung_cmd | 44 bits → 4 × Hamming(15,11) = 60 bits → 30 dibits, + 4 Costas symbols = 34 4-FSK symbols (tone_burst_constants.hpp:301-325, 382-411). CRC-12: poly 0x80F, init 0xFFF, over a 30-bit span, XOR an epoch term and a CRC domain (tone_burst_payload.cpp:98-129, 194-199). A 28-bit span variant is still compiled. | tone_burst_payload.cpp:142-173, 357-381, 427-437 | tone_burst_payload.cpp:175-188, 383-425; tone_burst_detector.cpp:403 | group_seq width as literal `0x3F`: connection.cpp:191; connection_arq.cpp:238; selective_repeat_arq.cpp:1619, 1650; connection_follow.cpp:103, 193, 208; connect_ack_tone.hpp:155, 166 |
| 11 | **Tone ACK rung word** (5 bits = `rate_hint \| rung_cmd<<3`) | b0-3 index: 1..12 OFDM `kRungIdx*`, 13..15 MC-DPSK (16-FSK, 16-FSK-F, DQPSK); b4 startup-probe flag. The NACK voice uses rung_cmd = 3 | inside #10 | split by hand: connection.cpp:231-232, 237-238, 244-245; MC-DPSK value connection_policy_rungs.hpp:87-91 | joined by hand: connection.cpp:249; connection_data.cpp:1411-1412, 1590-1591, 1644-1645, 1654-1655. Field definitions: waveform_selection.hpp:304-328, connection_policy_rungs.hpp:75-104 | index mask as literal `0x0F` instead of `kRungAuthorityIndexMask`: connection_rate.cpp:703, 711 |
| 12 | **Tone CONNECT_ACK word** (32 information bits of #10) | b0-1 waveform (0 MC-DPSK, 1 OFDM_CHIRP, 2 OFDM_NARROW); b2-5 Modulation; b6-8 CodeRate; b9-12 cw-1; b13-15 LadderRungId; b16 forced; b17 PHY mask; b18-22 SNR (2 dB steps from -20 dB); b23-25 fading (0.2 steps; 0 = unknown); b26-31 release (40 ms units, rounded up) | 32 bits mapped onto #10's fields (connect_ack_tone.hpp:152-173). CRC domain = a 12-bit mix of the two callsign hashes, never 0 (:139-148) | connect_ack_tone.hpp:64-86 | connect_ack_tone.hpp:89-113; ConnectFrame equivalent :118-135 | the mapping onto tone fields restates the field widths 6/16/3/1/2/2/2 instead of `kPayload*Bits` (:155-172) |
| 13 | **Compact OFDM DATA** (INV-OFDM-FRAME-001) | [0] v2 flags; [1-2] seq; [3] position = idx<<4 \| (count-1) (0xF0 = unknown); [4-5] length; [6-7] CRC-16(bytes 0-5) XOR seed low 16 bits; payload; PRBS pad | info bytes = cw × `getBytesPerCodeword(rate)` (frame_v2.cpp:1669-1676), plus a turbo CRC-32C XOR seed. Seed = MC-DPSK seed XOR 0x4F46444D "OFDM" (ofdm_data_frame.hpp:72-76; ofdm_data_frame.cpp:35-39). Turbo whitening (turbo_codec.cpp:26, 324-352). | ofdm_data_frame.cpp:54-79 | ofdm_data_frame.cpp:81-96 and 146-160 (two copies of the header parse); rebuild :120-142 and :172-186 (two copies of the rebuild) | — |
| 14 | **Compact MC-DPSK DATA** (INV-MCDPSK-FRAME-001) | [0] v2 flags; [1-2] seq; [3] length (at most 255); payload; zero pad | info bytes = floor(air_bits × num/den / 8) − 4, from its own exact-fraction table (mcdpsk_frame.cpp:16-40). air_bits = 648·cw; MFSK16_FAST uses half, rounded to 8 (mcdpsk_frame.hpp:41-47). Turbo CRC-32C XOR a splitmix64 seed of (src, dst) (mcdpsk_frame.cpp:52-62). No header CRC. | mcdpsk_frame.cpp:68-85 | mcdpsk_frame.cpp:117-138; candidate test :140-148 | header parsed by hand again at streaming_mcdpsk_decode.cpp:427-429; candidate test copied at tools/mcdpsk_seed_junk.cpp:119-127 |
| 15 | **FILE_START** (DATA payload) | [0] 0x01; [1] FileFlags (COMPRESSED = 0x01); [2] transfer id; [3-5] size24; [6-9] CRC-32 (IEEE) BE; [10..] name | inside #8/#13/#14. CRC-32 IEEE table at file_transfer.cpp:16-66 (a different CRC-32 from fec/crc32c.hpp) | file_transfer.cpp:366-384 | file_transfer.cpp:283-293, 427-482 | monitor_traffic.cpp:584-592 (`be32(p,2)`, `be32(p,6)`, `p[1]`); file_transfer.hpp:76-79; engine_trace.cpp:260-262 (bytes 6-10 literal) |
| 16 | **FILE_DATA** | [0] 0x02; [1] transfer id; [2-4] offset24; data | | file_transfer.cpp:394-404 | file_transfer.cpp:578-581 | monitor_traffic.cpp:536-574; file_transfer.hpp:80-81; selective_repeat_arq.cpp:90-91, 175-176, 312-313, 934-935 (type peek) |
| 17 | **TEXT_MESSAGE_OBJECT / BINARY_OBJECT** | [0] 0x04 or 0x05; [1] object id; content | `kMessageObjectPrefixBytes` = 2 (file_transfer.hpp:52) | connection_data.cpp (sender) | connection_handlers.cpp:1570-1650 | monitor_traffic.cpp:53-54, 387-389, 483-514 |
| 18 | **OBJECT_RESUME** | [0] 0x06; [1] object type; [2] object id; [3-5] offset24; the object's bytes from that offset | `kObjectResumeHeaderBytes` = 6 (file_transfer.hpp:54) | connection_data.cpp:101-108 | connection_handlers.cpp:1408-1441 | the parse is copied at monitor_traffic.cpp:396-417 |
| 19 | **v2 flags byte**: one byte, different meaning per frame type | b0 VERSION_V2 (always 1); b1 URGENT = PHYSICAL_BURST_END (DATA) = TURN_REQUEST (ACK); b2 COMPRESSED (never written); b3 ENCRYPTED = EPOCH_REBASE (DATA); b4 MORE_FRAG (DATA) = STATION_ID (IDENT, DISCONNECT, close ACK); b5 FINAL (DATA and SACK); b6-7 move epoch (DATA) = b6 CONNECT_FORCED_PROFILE (CONNECT_ACK) = b7 CONNECT_TONE_ACK_OK (CONNECT) | frame_v2.hpp:267-318 | selective_repeat_arq.cpp:19, 44-46; connection_arq.cpp:1702; connection_handlers.cpp:98, 765, 779 | streaming_decode_internal.hpp:15; streaming_frame_policy.hpp:208, 224; selective_repeat_arq.cpp:634, 1589; connection_handlers.cpp:436, 920 | — |
| 20 | **Callsign codecs** | hash24 = DJB2 with a reserved-value remap (frame_v2.cpp:286-295); call64 = 11 base-38 digits × 17 + SSID code, BE 8 B (:637-658); call48 = 9 digits BE 6 B, marker value 38^9 (:660-682) | — | frame_v2.cpp | frame_v2.cpp | `hashCallsign(` is called at 34 sites (address derivation; not a layout duplicate) |

**Dead layouts still compiled** (no caller in `src/` or `tools/`; tests only, from `grep -rl`):
- `FrameFlags`: frame_v2.hpp:22-28. Its 0x01 = MORE_DATA collides with `v2::Flags::VERSION_V2` = 0x01 (:269).
- `PHYMaskHeader` "PM" (20 B, with its own 4-bit version): frame_v2.hpp:423-463, frame_v2.cpp:347-430.
- `ChannelReport` (PROBE_ACK; SNR stored ×5): frame_v2.cpp:247-273.
- The 20-byte control form of CONNECT / CONNECT_ACK / CONNECT_NAK: frame_v2.cpp:738-800.
- The v2 codeword chain (CW1+ = [0xD5][index][18 B]; `splitIntoCodewords` / `reassembleCodewords`): frame_v2.cpp:1383-1456. frame_v2.hpp:195-213 still documents it as the DATA layout.

**Bit-order transforms that are part of the air format but are not field layouts:**
- control-frame whitening: frame_v2.hpp:943-985
- LDPC fixed-frame PRBS pad (xorshift32, seed 0x9E3779B9): frame_v2.cpp:1643-1666
- `FrameInterleaver`: fec/frame_interleaver.hpp
- carrier-LDPC interleaver (307·i mod 648N): fec/carrier_ldpc_interleaver.hpp:10-21
- turbo whitening, interleaver and channel tables (domains "TURBPI01", "TURBCH01", "TURBWH01"): turbo_codec.cpp:24-26, 58-60, 324-352
- tone ACK Costas prefix {0,1,3,2}: tone_burst_constants.hpp:257
- staircase symbol durations: tone_burst_constants.hpp:148-149. tools/measure_ack_staircase.cpp:378 restates `{12, 25, 50, 100}` and omits 200.

### Disagreements

- **D1 — the codeword-count field cannot carry a legal value.**
  - `packCWCountAndRung` writes `cw_count & 0x0F` (frame_v2.hpp:75) into MODE_CHANGE payload[5] and ConnectFrame byte 30.
  - `kMaxFixedFrameCodewords` = 16 (frame_v2.hpp:1036), and `recommendCWCount` returns 16 for wideband 16QAM, 32QAM and 64QAM (connection_policy_timing.hpp:354, 372).
  - A cw of 16 therefore goes out as **0**, which means "unspecified". The receiver recovers 16 only by re-deriving its own default: connection_handlers.cpp:884-886 and 717-719, connection_rate.cpp:1600-1602, monitor_station.cpp:414-416.
  - The same quantity has three other encodings: tone CONNECT_ACK uses cw−1 in 4 bits, covering 1..16 (connect_ack_tone.hpp:71, 102); BURST_HEADER uses a raw byte with a 1..16 check (frame_v2.cpp:551, 884); dead `PHYMaskHeader` uses (cw−1)&7, covering 1..8 (frame_v2.hpp:451).
  - Consequence: any sender whose cw is 16 while the receiver's default is not 16 splits the PHY. The only path found is the `ULTRA_FRAME_CW` override (connection_handlers.cpp:736-745, 889-894).
- **D2 — which half of the rung word is low is documented both ways.**
  - tone_burst_constants.hpp:361-363 says rung_cmd is "the low part of the absolute rung word".
  - tone_burst_payload.hpp:36-38 and 57 say rate_hint holds the low 3 bits and rung_cmd the high 2. The code agrees with tone_burst_payload.hpp: connection.cpp:231-232 and connection_data.cpp:1411-1412.
  - The split and join are hand-written at 8 sites with literals `0x7`, `3` and `0x3` instead of `kPayloadRateHintBits` / `kPayloadRungCmdBits`.
- **D3 — the two compact DATA layouts solve the same problem differently.** MC-DPSK (mcdpsk_frame.cpp) vs OFDM (ofdm_data_frame.cpp):
  - Length field: 1 B capped at 255 (mcdpsk_frame.cpp:44, 81) vs 2 B (ofdm_data_frame.cpp:71-72).
  - Header CRC: none vs a seeded CRC-16 (ofdm_data_frame.cpp:17-18, 73-75).
  - Pad: zeros (mcdpsk_frame.cpp:77) vs the fixed PRBS (ofdm_data_frame.cpp:77).
  - Info size: an exact-fraction formula with its own `rateFraction` table, so R1/3 = 1/3 and R7/8 = 7/8 (mcdpsk_frame.cpp:16-40), vs the LDPC base-matrix table, where R1/3 and R7/8 take R1/2's geometry (frame_v2.cpp:1669-1671; ldpc_rate_blocks.hpp:21-30).
  - Example: R1/4 at 3 codewords gives 56 B (MC-DPSK header comment) vs 60 B (OFDM formula), for the same "information bytes per frame at rate R".
- **D4 — one message, two quantizations: tone CONNECT_ACK vs the ConnectFrame CONNECT_ACK.**

  | Field | Tone CONNECT_ACK | ConnectFrame CONNECT_ACK |
  |---|---|---|
  | SNR | 2 dB steps, -20..+42 (connect_ack_tone.hpp:59-60, 73-74) | 0.25 dB steps, -20..+43.75 (frame_v2.hpp:373-381) |
  | Fading index | 0.2 steps, 0..1.2 (:61, 76-79) | 0.01 steps, 0..2.54 (frame_v2.hpp:388-401) |
  | TX release | 40 ms units, rounded up (:62, 80-81) | 10 ms units (frame_v2.hpp:696-699) |
  | Waveform code | 0/1/2 (:65-68) | `WaveformMode` 0x04/0x05/0x06 (frame_v2.hpp:36-38) |

  `connectAckFrameOf` (:118-135) converts the tone form into the frame form. The monitor then reads the 2 dB-quantized SNR as if it were a 0.25 dB reading (monitor_station.cpp:1325).
- **D5 — the learned M-FSK handshake signature models frames that are never sent** (handshake_mfsk.hpp:147-213).
  - The learner never sets the flags byte (always VERSION_V2) and never sets the rung or PHY-mask nibble of byte 30.
  - Real CONNECT frames carry `CONNECT_TONE_ACK_OK` 0x80 (connection_handlers.cpp:98). Real CONNECT_ACK frames carry `CONNECT_FORCED_PROFILE` 0x40 (:765, :779) and a LadderRungId in byte 30.
  - By my reading of the 4-bit tone packing (handshake_mfsk.hpp:76-94), symbols 6 (flags high nibble) and 60 (byte 30 high nibble) are learned as "fixed" at values real frames do not carry. Not run; see Not verified.
  - The header comment ("A frame layout change re-learns itself", :141) holds only for the fields the learner randomizes.
- **D6 — v2 header offsets are written out by hand in 4 parsers and 3 packers** (frame_v2.cpp:801-837, 839-866, 955-1061, 1184-1287, 1575-1621). None of the offsets is a named constant:
  - Header-CRC span `15` appears as a literal at frame_v2.cpp:992, 1022, 1265, 1617; streaming_encoder.cpp:1079; handshake_mfsk.hpp:50.
  - Control-CRC span appears as `18` at frame_v2.cpp:1606 and streaming_mcdpsk_decode.cpp:1498, but as `SIZE - 2` at frame_v2.cpp:832, 852.
  - TOTAL_CW offset `12` appears at 8 sites outside frame_v2.cpp.
  - Type offset `2` appears at ~14 sites.
  - Magic bytes `0x55/0x4C` appear at 10 sites.
- **D7 — the 2-bit move epoch has four wire homes with four independent position constants:**
  - DATA flags b6-7: frame_v2.hpp:299-300
  - descriptor seq b13-14: descriptor_window_anchor.hpp (`kEpochShift`, `kEpochMask`)
  - SACK bitmap b16-17: literals at selective_repeat_arq.cpp:962, 1688, 1862
  - tone ACK b40-41: tone_burst_constants.hpp:309, 324

  The widths agree today; nothing ties them together.
- **D8 — the 6-bit tone group_seq width is restated as `0x3F` at 9 sites** (row 10), not as `kPayloadGroupSeqBits` (tone_burst_constants.hpp:303). Widening the field would leave those modulo arithmetics wrong without any compile error.
- **D9 — the descriptor flag bit 2 is documented both ways.** frame_v2.hpp:493-494 says "bit2 = next descriptor is light". frame_v2.hpp:561 says "0x04 is reserved (0), never reuse", and `burstDescriptorFlags` (streaming_frame_policy.hpp:134-145) never sets it.
- **D10 — the CONNECT size is documented three ways.** The code says 34 B = 17 + 15 + 2 (frame_v2.hpp:666, 672; static_asserts at :1042-1045). The comment diagram says "SRC_CALL 10B … = 17 bytes payload" (frame_v2.hpp:645-649). frame_v2.hpp:403 says "~41 bytes = 3 codewords". The brief's "36 B CONNECT" is also stale; the code gives 34 B.
- **D11 — other stale field ranges in comments.**
  - CW count "1..8" at frame_v2.hpp:689-690 and frame_v2.cpp:1090, 1118, 1162; the range is 1..16.
  - Callsign "max 9 chars" at frame_v2.cpp:1082; `kMaxCallsignTextChars` is 14 (frame_v2.hpp:129).
  - "An ACK frame built by makeNack" (frame_v2.hpp:740): `makeNack` builds a NACK, and its callers overwrite the type.
- **D12 — the compact OFDM rebuild exists twice, and the copies differ.** `decode` writes `total_cw = cw_count` unsanitized (ofdm_data_frame.cpp:135); `rebuildFrame` writes `sanitizeFixedFrameCodewords(cw_count)` (:181). The header parse is also duplicated verbatim (:81-96 vs :146-160).
- **D13 — the "rewrite TOTAL_CW and recompute both CRCs" patch exists twice**: streaming_encoder.cpp:1076-1085 and handshake_mfsk.hpp:45-58. Both exist because `ConnectFrame::serialize` hard-codes `kConnectFrameCodewords` (frame_v2.cpp:1209) instead of taking the frame form as a parameter.
- **D14 — flags, seq and caps fields mean different things per frame type** (row 19). The header seq is:
  - a window anchor on BURST_HEADER
  - callsign bytes on IDENT
  - the 0xFFFF sentinel on DISCONNECT and the close ACK
  - 0xFFFE on pad frames

  ConnectFrame byte 25 is the capabilities bitmap on CONNECT and the fading index on CONNECT_ACK, which is why PHY_MASK_V1 moved to byte 30 bit 7 on CONNECT_ACK only (frame_v2.cpp:1230-1233, 1311-1318). `v2::Flags::COMPRESSED` (0x04) is never written; file compression uses `FileFlags::COMPRESSED` (0x01) inside FILE_START.
- **D15 — the 648-bit air block is defined 10 times:**
  - frame_v2.hpp:807
  - mcdpsk_frame.hpp:34
  - fec/carrier_ldpc_interleaver.hpp:10
  - fec/ldpc_codec.hpp:83
  - fec/frame_interleaver.hpp:35
  - connection_policy_timing.hpp:81
  - streaming_decode_policy.hpp:43
  - ofdm/demodulator_impl.hpp:199
  - ofdm/demodulator_constants.hpp:15
  - frame_v2.cpp anonymous namespace (`kLdpcCodewordBits`)

  Z = 27 is defined 3 times (ldpc_rate_blocks.hpp:15; ldpc_encoder.cpp:24; ldpc_decoder.cpp:12), plus the literal `payload[5] = 27` (frame_v2.cpp:556).
- **D16 — there is no version field (claim confirmed).**
  - The magic "UL" is constant (frame_v2.hpp:216).
  - `Flags::VERSION_V2` is a constant 1 on every v2 frame. It is read on receive only by the monitor's MC-DPSK seed-candidate test (mcdpsk_frame.cpp:143) and its tool copy (tools/mcdpsk_seed_junk.cpp:122).
  - Compact frames carry no magic, no type and no version; a peer is recognized only by its CRC seed.
  - The tone ACK and the tone CONNECT_ACK carry nothing that names a version.
  - The only versioned formats are the dead `PHYMaskHeader` (frame_v2.hpp:427) and the engine trace file (engine_trace.cpp:455-456), which is not an air format.
  - Capability bits (ModeCapabilities, PHY_MASK_V1, CONNECT_TONE_ACK_OK) are the only negotiation. An incompatible build (e.g. a CONNECT payload size change) fails CRCs silently.
- **D17 — five CRC families with ad hoc seeding:**
  - CRC-16-CCITT (frame_v2.cpp:328-341), including an inverted-copy variant in the dead PHY mask header
  - the compact OFDM header CRC-16 XOR seed (ofdm_data_frame.cpp:17-18)
  - CRC-32C (fec/crc32c.hpp) XOR a per-direction seed (mcdpsk_frame.cpp:52-62; the OFDM seed adds the "OFDM" tweak, ofdm_data_frame.hpp:72-76)
  - CRC-32 IEEE for file content (file_transfer.cpp:16-66)
  - CRC-12 XOR a call domain (connect_ack_tone.hpp:139-148; tone_burst_payload.cpp:98-129)

  The seed and domain derivations are three different hash mixes of the same two callsign hashes.

### Proposed single home

**`src/wire/`** — one module that owns every air layout. The `Modulation` and `CodeRate` enums stay internal; `src/wire/` maps them to wire codes.

```cpp
namespace ultra::wire {
inline constexpr uint8_t kWireVersion = 3;            // bumped on any layout change
struct Field { uint16_t bit, width; };                // MSB-first byte layouts and LSB-first words both declared
// One constexpr field table per layout, static_assert-tiled (like tone_burst_constants.hpp:326-334):
namespace v2hdr { constexpr Field magic{0,16}, type{16,8}, flags{24,8}, seq{32,16}, src{48,24},
                  dst{72,24}, total_cw{96,8}, len{104,16}, hcrc{120,16}; constexpr size_t kCtrlBytes=20; }
// Typed messages, each with pack(): Bytes and parse(ByteSpan) -> std::optional<T>:
struct ControlHeader; struct SackAck; struct ModeChange; struct BurstDescriptor; struct Disconnect;
struct Ident; struct Connect; struct ToneAck; struct ToneConnectAck; struct CompactOfdmData;
struct CompactMcDpskData; struct FileStart; struct FileData; struct MessageObject; struct ObjectResume;
// One codec per shared sub-field, used by every layout that carries it:
uint8_t cwCode(int cw /*1..16*/); int cwOf(uint8_t);  // one encoding: cw-1 in 4 bits
struct RungWord { uint8_t index; bool probe; };        // 5-bit; semantics from the rung-table home
struct Epoch2;  struct SnrQ{float step, floor;};  struct FadingQ;  struct ReleaseQ;
uint32_t directionSeed(uint32_t src, uint32_t dst, Waveform, uint8_t version = kWireVersion);
uint16_t callDomain(uint32_t initiator, uint32_t responder);
FrameType peekType(ByteSpan);  bool isV2(ByteSpan);  // replaces every [2] / 0x55 0x4C peek
inline constexpr int kAirBlockBits = 648;             // the one definition (FEC reads it too)
}
```

**Version.** The version travels where it costs nothing:
- one CONNECT payload byte. ConnectFrame goes from 15 to 16 B, and 17 + 16 + 2 = 35 B still fits both the 2 × 20 B and the 1 × 40 B forms. A mismatch gets a CONNECT_NAK with reason "wire version".
- `kWireVersion` is folded into `directionSeed` and `callDomain`, so in-session frames from another version fail deterministically, and a monitor can try the previous version's seed to recognize it.

**Sites that become callers of `src/wire/`** (their bodies move into it):
- frame_v2.cpp serializers and parsers; ofdm_data_frame.cpp; mcdpsk_frame.cpp; connect_ack_tone.hpp; tone_burst_payload.cpp pack and unpack (Hamming, CRC and dibits stay in waveform)
- descriptor_window_anchor.hpp; file_transfer.cpp:366-404, 427-482, 578-581; connection_data.cpp:101-108
- connection.cpp:191-249 and connection_data.cpp:1411-1655 (switch to `RungWord`)
- selective_repeat_arq.cpp:956-963, 1687-1693, 1861-1869 (switch to `SackAck`)
- streaming_encoder.cpp (switch to `peekType` and `Connect::pack(form)`)
- streaming_ofdm_decode.cpp and streaming_mcdpsk_decode.cpp magic checks (switch to `isV2`)
- monitor_traffic.cpp:396-417, 533-592 and connection_handlers.cpp:1408-1441 (switch to `ObjectResume` / `FileStart::parse`)
- engine_trace.cpp:252-268 redaction (uses the codecs)

**Deleted:**
- `FrameFlags`; `PHYMaskHeader`; `ChannelReport`; the 20-byte control-form CONNECT; the CW1+ chain and its docs (frame_v2.hpp:195-213)
- `v2::Flags::COMPRESSED` / `URGENT`; the 28-bit tone CRC span variant
- the duplicated `parseHeader` / `parseHeaderWithSeed` / `rebuildFrame` bodies
- the hand CRC patches (streaming_encoder.cpp:1076-1085, handshake_mfsk.hpp:45-58)
- the 9 duplicate 648 and 2 duplicate Z constants
- streaming_mcdpsk_decode.cpp:427-429; tools/mcdpsk_seed_junk.cpp:119-127 (call `candidateFrameShape`)
- the `0x3F` / `0x0F` / `<<16` literals

The M-FSK signature learner (handshake_mfsk.hpp) should then draw every field from the `Connect` field table, flags included.

### Not verified

- D5's impact: symbols 6 and 60 were derived by reading the packing (`codewordTones`, systematic info bits first, 4 bits per tone) and were not run. The effect on `signatureZ` is not measured.
- D1 in practice: no live path was found that sends cw 16 for a rung whose default is not 16, apart from the `ULTRA_FRAME_CW` env override.
- connection_arq.cpp:394-397 assumes "a frame without the v2 magic is a compact session frame". The compact decoders rebuild a v2 frame (ofdm_data_frame.cpp:128-139, mcdpsk_frame.cpp:126-137) before delivery, so this branch may never see a compact frame. Not traced end to end.
- BURST_HEADER `group_size` (payload[0]) is not range-checked in `ControlFrame::deserialize` (frame_v2.cpp:874-885 checks only mod, rate and cw). The downstream clamp in `setBurstGroupSizeFromDescriptor` was not read.
- PROBE / PROBE_ACK / BEACON / KEEPALIVE: their receive handling was not traced; no builder was seen except the dead `ChannelReport`.
- tests/ was not searched beyond counting users of the dead layouts.

## 9. Clocks

Count: **5 time sources** in the shipped code:

1. `steady_clock`, read directly in ~25 places;
2. `SDL_GetTicks`, GUI only;
3. the frontend's elapsed-ms tick, fed into `Connection` and `SelectiveRepeatARQ` countdowns;
4. **four separate receive-sample counters**: decoder `lifetime_fed_`, decoder ring `total_fed_`, `ToneBurstAckMonitor::total_samples_fed_`, `MonitorStation::samples_fed_`;
5. `system_clock`, for UTC, file names and RPC deadlines only.

The wall-clock reads that feed a decision, by layer:

| Layer | Decision reads | Notes |
|---|---|---|
| PHY/decoder (`streaming_*`) | **11** call sites (7 decisions) | Plus ~14 sample-clock decision sites. **src/ofdm, src/psk, src/sync and src/waveform hold no wall-clock read** (grep count = 0). |
| Modem engine / StationCore | **10** | Includes the carrier sense's implicit `Clock::now()` default arguments. |
| Protocol | **5 decisions** of `Connection`'s **11** direct wall-clock reads | The 11 = 10 `steadyNow()` calls + 1 direct `steady_clock::now()`. **The plan's 11 is confirmed.** Plus 2 indirect: `rx_activity_query_` and `channel_busy_query_`, both answered on wall clock. Plus the tick countdowns. |
| GUI frontend | **22** (app.cpp) + 1 (app.hpp) + 3 (audio_engine.cpp) | |
| TNC frontend | **9** + tick-accumulated PTT tail | |
| Simulator | 1 | The OTASim 10 ms session pacing. |

Logging, profiling and display-only reads were counted per file, not tabled:

| Group | Reads |
|---|---|
| logging.hpp | 2 |
| timing_profiler.hpp | 2 |
| phy_diagnostics.hpp | 3 |
| diagnostics_recorder.cpp | 3 |
| event_buffer.cpp | 1 |
| session_summary.cpp | 1 |
| streaming_ofdm_decode.cpp:1649, 2704, 3091, 3117 | 4 |
| streaming_sync_acquisition.cpp:780, 863 | 2 |
| streaming_decoder.cpp:1724 (constellation cache) | 1 |
| modem_engine.cpp:481, 661 (TXLAT) | 2 |
| connection_data.cpp:1522 (TXLAT) | 1 |
| audio_engine.cpp:241, 422 (TXLAT) | 2 |
| app.cpp:69, 223, 834, 872, 945, 1775, 1898, 4701, 4706 | 9 |
| waterfall.cpp:192 | 1 |
| main.cpp:935 | 1 |
| main_gui.cpp:85 | 1 |
| monitor_utc.hpp:20 | 1 |
| callbook.cpp:246 | 1 |
| off_air_file.cpp:81 | 1 |
| replay/bundle_loader.cpp:66 | 1 |
| audio_plane.cpp:85 | 1 |
| session_context.cpp:49 | 1 |
| ota_simulator_service.cpp:39, 71 | 2 |

Outside modem timing, not tabled:

| Group | Reads | What |
|---|---|---|
| otasim_client/ota_audio_backend.cpp | 11 | RPC deadlines, reconnect |
| ptt/*.cpp | 13 | CAT timeouts, polling |
| widgets/settings.cpp | 4 | UI test deadlines |
| monitor_window.cpp:523 | 1 | hourly auto-save budget |
| tnc_server.cpp:672 | 1 | port-scan seed |
| tools/otasim_ctl.cpp | 2 | |
| tools/ota_simulator.cpp:495 | 1 | |
| tools/measure_*.cpp, mcdpsk_seed_junk.cpp | 5 | benchmarks |

### Sites

| # | file:line | what | clock source | units | decision | callers |
|---|---|---|---|---|---|---|
| **PHY / decoder** | | | | | | |
| D1 | src/gui/modem/streaming_decoder.hpp:581-586 | `rxSignalActiveWithin(ms)` | steady | ms | "RX evidence within N ms" | modem_engine.cpp:1181 → Connection handshake carrier sense (connection_session.cpp:607, window = CONNECT airtime), StationCore ACK defer (station_core.cpp:384, 520), idle-noise gate (streaming_sync_acquisition.cpp:1531-1532, kIdleQuietMs 12000) |
| D2 | streaming_decoder.hpp:591-596 | `stampRxSignal()` writer | steady | ms | feeds D1 | streaming_sync_acquisition.cpp:64, 1361; streaming_decoder.cpp:955 |
| D3 | streaming_decoder.hpp:610-615 | `stampAnchoredBackstop()` | steady | ms | backstop provenance (INV-TONE-ACK-005) | streaming_sync_acquisition.cpp:581 → station_core.cpp:413 |
| D4 | streaming_decoder.hpp:838-844 | `stampRxSubstantive()` | steady | ms | "new inbound since the ACK armed" | streaming_ofdm_decode.cpp:1246, 2039, 2247, 2763; streaming_mcdpsk_decode.cpp:867, 1121; streaming_burst_interleave.cpp:1334; streaming_decoder.cpp:956 → station_core.cpp:411, 519 |
| D5 | streaming_ofdm_decode.cpp:301-318 (+ stamps streaming_mcdpsk_decode.cpp:53, 1108) | `mcBurstAudioStalled`: wall time since the feed last advanced > samples_needed→ms + 1000 | steady + total_fed_ | ms | end a compact MC-DPSK burst on a stopped feed | MC-DPSK continuation |
| D6 | streaming_sync_acquisition.cpp:1351, 1559-1565, 1658-1668 | frame-wait timeout: `max(wall since feed advanced, audio since sync)` vs `max(FRAME_TIMEOUT_MS=5000, need+2000)` | steady + total_fed_ | ms | give up waiting for a frame | checkIfReadyToDecode |
| D7 | streaming_burst_interleave.cpp:327, 371-375 | burst drain yield, `kBurstDrainWallBudgetMs = 30` | steady | ms | CPU budget (legitimate wall use) | burst accumulate |
| D8 | streaming_burst_interleave.cpp:309-312 | burst group timeout | **audio** (lifetime_fed_) | ms | time out a burst group | — |
| D9 | streaming_burst_interleave.cpp:343, 410-416 | late-join member silence | audio | ms | finalize a late-joined group | — |
| D10 | streaming_ofdm_decode.cpp:3441-3447 | turbo HARQ "same reception" < 3000 ms | audio | ms | no self-combine | — |
| D11 | streaming_sync_acquisition.cpp:547-575 | anchored-burst backstop: `fed_now > arm_abs + kBackstopWindowSamples` | **ring total_fed_** | samples | fire the re-confirm ACK | — |
| D12 | streaming_decoder.hpp:678-690, 703-715 | `msSinceLastAnchor`, `burstAirSamplesRemaining` | ring total_fed_ | ms / samples | listen-before-ACK geometry | station_core.cpp:348, 383, 483, 521 |
| D13 | src/waveform/tone_burst_ack/tone_burst_ack_monitor.cpp:44, 92, 119 | listen-window deadline | **its own** `total_samples_fed_` | samples | disarm the tone-ACK window | Connection::armToneBurstAckListenWindow (connection_arq.cpp:1404-1424) via streaming_decoder.cpp:438 |
| D14 | src/sync/frame_arrival_policy.hpp:206; src/sync/signal_policy.hpp:93 | arrival-plan comparisons | total_fed_ | samples | wait for audio | sync controller |
| **Modem engine / StationCore** | | | | | | |
| M1 | src/gui/modem/modem_carrier_sense.cpp:13-28 | `peerTxReleaseRemainingMs`: wall since max(last decode completion, CS lastBusyAt, lastActiveAt) vs the peer's release | steady | ms | hold our TX through the peer's VOX release | protocol / frontends |
| M2 | modem_rx_decode.cpp:60; modem_dual_listen.cpp:109, 130 | `last_rx_complete_time_` stamped at decode **completion** | steady | — | input to M1 | — |
| M3 | src/audio/spectral_carrier_sense.hpp:100-124 (default args `Clock::now()`); .cpp:364-373 | `observe(samples, count)` stamps a whole chunk at one wall time; `busy()`, `idleFor(guard)`, `active()` judge on wall time (hang 250 ms) | steady (implicit) | ms | carrier sense | modem_rx.cpp:223, 230; modem_engine.hpp:463, 468 (`channelIdleForTx`, `channelActiveForTx`); monitor_runner.cpp:87, 123 |
| M4 | src/gui/modem/station_core.cpp:36-40, 404, 532 | ACK defer deadline = wall now + `deferredToneAckBudgetMs(air_rem)` (air_rem in samples, `/48` at :391) | steady | ms | send / hold / drop the deferred tone ACK | StationCore::tick (GUI and TNC) |
| M5 | station_core.cpp:413 | `toneAckIsTimerReconfirm(nowMs(), lastAnchoredBackstopMs())` (connection_policy_arq.hpp:190) | steady vs D3 | ms | ACK provenance | — |
| M6 | station_core.cpp:483, 497-500 | `since_anchor_ms` (audio, D12) vs `expectedPeerResendMs()` (protocol model) | audio | ms | drop an ACK that would key into the resend | — |
| **Protocol** | | | | | | |
| P0 | src/protocol/connection.hpp:321-329 | `steadyNow()`, injectable (`setSteadyClock`); traced by protocol_engine.cpp:90-101 | steady / injected | — | — | P1-P10 |
| P1 | connection_rate.cpp:1291-1305 | `noteDataBurstKeydown` play-head carry: `last_data_burst_end_ = max(now, prev end) + airtime`; returns `queue_delay_ms` | steady | ms | **added to the ARQ round timeout** (connection_arq.cpp:1482-1484, 1740-1748; connection.cpp:107-108) | DATA rounds |
| P2 | connection_arq.cpp:1475-1480 | IDENT lead pushes the play head | steady | ms | round deadline | — |
| P3 | connection_rate.cpp:1308-1320 → :1413-1421 | `elapsedSinceLastDataBurstEndMs` → `retxTroughDeferMs(…, elapsed_ms)` → `arq_.deferPendingRetransmits(hold_ms)` | steady | ms | trough-pacing hold | zero-progress RTO round |
| P4 | connection_follow.cpp:661-668 | `isCrossingLaunchAckCopy`: `steadyNow() < last_data_burst_end_` | steady | — | waveform-follow probation | — |
| P5 | connection_rate.cpp:249-255 | goodput controller `group_s` from wall dt (1-60 s, default 10) | steady | s | rate decision | — |
| P6 | connection_rate.cpp:1525, 1532 | ladder telemetry | steady | s | stats only | — |
| P7 | connection_data.cpp:250, 299 | message `elapsed_ms` to the host | steady | ms | host report | — |
| P8 | connection_session.cpp:1023-1030 | retry-jitter RNG seed | steady | — | seed only | — |
| P9 | connection_data.cpp:1521-1523 | TXLAT diag | steady | µs | log | — |
| P10 | connection_session.cpp:600-607 | handshake carrier sense = tx_active ‖ channel_busy (M3) ‖ `rx_activity_query_` (D1) | steady (indirect) | ms | CONNECT retry listen-before-talk | — |
| P11 | connection.hpp:304 `tick(elapsed_ms)`; selective_repeat_arq.cpp:1318 `arq_time_ms_ += elapsed_ms`; connection_follow.cpp:848 `follow_clock_ms_`; connection.hpp:1518-1519 SNR pool aging; connection.cpp:474, 941 | every protocol countdown (RTO, retries, patience, holds) | **frontend elapsed** | ms | all protocol timeouts | ProtocolEngine::tick (protocol_engine.cpp:1005) |
| **Frontends: GUI** | | | | | | |
| G1 | src/gui/app.cpp:2226-2248 | protocol tick: SDL_GetTicks delta; `if (elapsed > 0 && elapsed < 1000) protocol_.tick(elapsed)` | SDL | ms | drives P11 | render loop |
| G2 | app.hpp:171-178; app.cpp:3472, 3573 | `keyedUntilAfterQueuing(duration_ms)` → `tx_end_time_` | steady | ms | modeled TX air end | TX queue |
| G3 | app.cpp:4540-4552 | sim: tx_in_progress_ ends at tx_end_time_; radio: `audio_.isTxPlayedOut()` | steady / steady ns | — | end of TX | — |
| G4 | app.cpp:4551, 4558-4561 | PTT release = SDL_GetTicks + `settings_.tx_tail_ms` (default 50, settings.hpp:69) | SDL | ms | PTT off | — |
| G5 | app.cpp:1430, 1444-1465 | radio-path capture pause/resume at tx_end_time_ − margin + receiveRecoveryMs | steady | ms | receive blanking | — |
| G6 | app.cpp:3173-3200, 3276-3300 | carrier-sense TX defer: earliest_flush/backoff, kMaxTxDeferMs 4000, kInQsoDataMaxDeferMs 40000 (app.hpp:229-233) | steady | ms | listen before TX (GUI only) | — |
| G7 | app.cpp:1281, 1294 | file-cancel RX drain 5000 ms (app.hpp:234) | steady | ms | drop RX audio | — |
| G8 | app.cpp:659, 2808-2811 | incoming-call prompt age vs `accept_delay_ms` | SDL | ms | auto-accept | — |
| G9 | app.cpp:1139-1148, 2126, 2156, 3647, 3687 | audio init / RX start deferral; 200 ms capture warm-up | SDL | ms | feed gating | — |
| G10 | app.cpp:1543, 2602 | device probe (1 s), CAT reopen | SDL | ms | I/O polling | — |
| G11 | app.cpp:616, 2722 | scenario script | steady | — | test harness | gui_qso_scenario.sh |
| G12 | src/gui/audio_engine.cpp:389-401, 411, 440-444 | `isTxPlayedOut` = queue empty && now ≥ `tx_air_end_ns_` (callback time + samples handed out) | steady ns + samples | ns | end of air (INV-TX-AIR-END-001) | G3, TNC |
| G13 | audio_engine.cpp:478-488, 512-519 | `setRxKeyed(false)`: hold = now + `receiveRecoveryMs()`; the capture callback zeros samples on wall time | steady ns | ns | receive blanking | — |
| **Frontends: TNC** | | | | | | |
| T1 | tools/ultra_tnc.cpp:1304-1311 | `station.tick(clamp(elapsed, 1, 1000))` | steady | ms | drives engine_.tick (:493) → P11 | main loop |
| T2 | src/tnc/tnc_server.cpp:327, 438-446, 557-570 | server timer: elapsed → TNCSession tick quantized to `kSessionTickMs = 100` (:22) | steady | ms | IAMALIVE/BUFFER only | — |
| T3 | tools/ultra_tnc.cpp:541-557, 1059 | `receiveBlankedWhileKeyed`: now − last_tx_audio < `kPttTailMs(200)` + receiveRecoveryMs | steady | ms | receive blanking | tick |
| T4 | tools/ultra_tnc.cpp:762-777, 863-865 | `noteTxQueued` → `tx_keyed_until_ms_` (+samples·1000/fs + 100 ms) → `fe.tx_active` | steady + samples | ms | "we are keyed" (protocol tx_active) | StationCore |
| T5 | src/tnc/tnc_bridge.cpp:874-906, 1175-1195 | PTT tail accumulates tick elapsed to `kPttTailMs = 200` (tnc_bridge.hpp:286); TX stall `kTxStallMs` | tick elapsed | ms | PTT off; drop stalled TX | bridge_.tick |
| T6 | tools/ultra_tnc.cpp:277, 290 | quit deadline 30 s | steady | s | shutdown | — |
| **Monitor / simulator** | | | | | | |
| S1 | src/gui/modem/monitor_station.cpp:640-642, 922-938, 1538-1539, 1618 | `audioTimeMs()` = samples_fed_·1000/fs: duplicate memory, session ends | **own** audio counter | ms | monitor decisions | — |
| S2 | src/ota_simulator_service/ota_simulator_service.cpp:1076-1093 | 10 ms session clock, unless `sample_clock_pacing` | steady | ms | sim pacing | OTASim |

### Disagreements

- **One airtime on three clocks.** Take a single DATA round.
  - The play-head queue delay is computed in wall time (connection_rate.cpp:1291-1296) and added into the round timeout (connection_arq.cpp:1482-1484).
  - That timeout counts down on the frontend's elapsed-ms tick: SDL_GetTicks deltas in the GUI (app.cpp:2226-2248), `steady_clock` deltas in the TNC (ultra_tnc.cpp:1307-1311).
  - The same round's tone-ACK listen window is armed in the tone monitor's **own sample counter** (connection_arq.cpp:1404-1424 → tone_burst_ack_monitor.cpp:44).
  - The trough-pacing hold takes wall-clock elapsed (connection_rate.cpp:1413) and lands on tick-counted slot timers (`deferPendingRetransmits`, :1421).

  Under replay at 15-25x real time, or after a render stall, these drift apart.
- **Three tick policies drive one `Connection`.**
  - The GUI **drops** any elapsed ≥ 1000 ms (app.cpp:2247): a 2 s stall freezes every protocol timer for 2 s.
  - The TNC **clamps** to [1, 1000] (ultra_tnc.cpp:1310): a stall counts 1 s, and a sub-millisecond loop counts 1 ms.
  - The TNC server re-quantizes its session to 100 ms steps (tnc_server.cpp:563-566), but that path drives only TNCSession, not `Connection`.
- **The PTT tail differs in value and clock.** The GUI uses `tx_tail_ms = 50` (settings.hpp:69) against `SDL_GetTicks` (app.cpp:4551). The TNC uses `kPttTailMs = 200` (tnc_bridge.hpp:286), accumulated from tick elapsed (tnc_bridge.cpp:1190).
- **Receive blanking differs too.**
  - GUI: `receiveRecoveryMs` after `setRxKeyed(false)` (audio_engine.cpp:482).
  - GUI radio path: `tx_end_time_ − 100 ms + receiveRecoveryMs` (app.cpp:1444).
  - TNC: `kPttTailMs + receiveRecoveryMs` from the last queued audio (ultra_tnc.cpp:554-556).
- **The decoder's documented clock contract is false.** streaming_decoder.hpp:1461-1466 says "every decode gate that waits for audio" runs on the audio clock and only the drain budget and `mcBurstAudioStalled` stay on wall time. Also on wall time:
  - the frame-wait timeout's wall arm (streaming_sync_acquisition.cpp:1559-1668, `max(wall, audio)`);
  - the four evidence stamps D1-D4, which gate `Connection` (P10), the StationCore ACK defer (M4-M5) and the idle-noise observation (sync_acquisition:1532, 12 s window).
- **Backstop provenance mixes clocks.** The backstop fires on the ring sample count (streaming_sync_acquisition.cpp:570). It is stamped in wall ms (streaming_decoder.hpp:610-615) and judged against `StationCore::nowMs()` (station_core.cpp:413). In replay it no longer follows the audio.
- **The ACK defer mixes clocks.** `air_rem` comes in samples, is turned into ms with a hard-coded `/48` (station_core.cpp:391), and set as a wall deadline (:404, checked :532). Its neighbour `since_anchor_ms` (:483) is audio time.
- **Carrier sense runs on wall time.** One `Clock::now()` stamps a whole fed chunk (spectral_carrier_sense.cpp:364-373); the GUI feeds at ~60 Hz, in bursts after a stall. M1 also takes `last_rx_complete_time_`, stamped when the decode **finishes** (modem_rx_decode.cpp:60), not when its audio ended: the decode's CPU latency stretches the peer-release estimate. MonitorRunner runs a carrier sense on wall time (monitor_runner.cpp:87, 123) while the monitor's own logic runs on audio time (monitor_station.cpp:640).
- **Four sample counters, one stream.**
  - ring `total_fed_`, reset each epoch (streaming_decoder.cpp:1777);
  - `lifetime_fed_`, never reset (streaming_decoder.cpp:602);
  - `ToneBurstAckMonitor::total_samples_fed_` (tone_burst_ack_monitor.cpp:92);
  - `MonitorStation::samples_fed_` (monitor_station.cpp:1538).

  D11 and D12 use the resetting counter and D8-D10 the monotonic one.
- **Two wall clocks in one GUI PTT chain.** `tx_end_time_` is `steady_clock` (app.cpp:3472) and gates `tx_in_progress_` (4540). The PTT deadline then uses `SDL_GetTicks` (4551, uint32 ms, wraps at ~49.7 days; the SDL_TICKS_PASSED macro covers the wrap).
- **A rate decision reads wall time.** The goodput controller's `group_s` (connection_rate.cpp:249-255) is replayable only because ProtocolEngine traces every `steadyNow()` (protocol_engine.cpp:90-101). The tick-driven countdowns P11 are recorded as tick inputs (engine_trace_replay.cpp:375), not as times.
- **Stale comment.** app.cpp:2225 names `virtualProtocolLoop`; no such function exists.

### Proposed single home

`src/core/station_clock.hpp`. The station's one time base is the receive sample count. The RX feed is the only writer: it stays continuous while keyed, because the GUI radio path and the TNC both feed zeros. Wall time enters only at the device edge and in an explicit allowlist.

```cpp
struct AudioTime { uint64_t samples = 0; };                    // monotonic, never reset
class StationClock {
public:
  explicit StationClock(double fs = 48000.0);
  void advanceRx(size_t n);                                     // ONLY ModemEngine::feedAudio (and MonitorStation per file)
  AudioTime now() const;  int64_t nowMs() const;
  AudioTime after(uint32_t ms) const;  bool reached(AudioTime) const;
  // TX on the same scale: air end of queued audio = now + queued samples + device latency
  void noteTxQueued(size_t samples, uint32_t device_latency_ms); AudioTime txAirEnd() const;
};
inline constexpr uint32_t kPttTailMs = /* one value, one place */;
```

- **Become callers:**
  - `Connection`: `steadyNow()`, `setSteadyClock` and the tick countdowns become `AudioTime` deadlines, and the play head becomes `txAirEnd()`;
  - `SelectiveRepeatARQ` (`arq_time_ms_`), `follow_clock_ms_`, the SNR pool aging;
  - `ToneBurstAckMonitor` (its counter is deleted) and the decoder (`lifetime_fed_` becomes the clock; `total_fed_` stays a ring index only);
  - D1-D4 (stamp `AudioTime`), `SpectralCarrierSense::observe(samples, AudioTime)` (one stamp per frame, not per chunk), M1-M6 (stamp `last_rx_complete` at the frame's audio end);
  - G2-G5 and T3-T5 (one `txAirEnd` + `kPttTailMs` + `receiveRecoveryMs` rule for both frontends);
  - MonitorStation (`audioTimeMs()` becomes the clock).
- **Deleted:**
  - `StationCore::nowMs` (station_core.cpp:36-40);
  - `ModemEngine::last_rx_complete_time_` as a wall time point;
  - the `SDL_GetTicks` → `protocol_.tick` path (app.cpp:2226-2248) and the TNC elapsed clamp (ultra_tnc.cpp:1304-1311), which become one shared "advance the station" step;
  - the GUI-only `tx_tail_ms` versus TNC `kPttTailMs` split;
  - `ToneBurstAckMonitor::total_samples_fed_`;
  - the per-file `audioClockMs(samples*1000/48000)` helpers.
- **Allowlisted on wall time:**
  - the CPU drain budget (D7), feed-stall detection (D5 and D6's wall arm), device and RPC/CAT timeouts, UI/startup timers (G8-G10), diagnostics and logging;
  - TNCSession IAMALIVE/BUFFER (host keepalives, wall by nature).

### Not verified

- **The audio clock may stall in the sim path.** In the GUI sim path (OTASim, not the radio path), it is not verified that capture keeps delivering samples, as zeros, while keyed. If it pauses, an audio clock stalls during our own TX: the home needs a fill or a wall bridge there.
- **`elapsed == 0` ticks may differ.** app.cpp:2247 also drops elapsed = 0. Whether any timer relies on a 0-ms tick in the TNC (clamped to 1) is not checked.
- **The 11 `Connection` reads are not the full count.** It does not include wall-clock reads reached through callbacks other than `rx_activity_query_` and `channel_busy_query_` (e.g. `tx_active_provider_`: the GUI reads `tx_in_progress_`, set from G2/G3; the TNC reads T4).
- **ptt/*.cpp, otasim_client and settings.cpp reads were classified from the grep lines, not read in full.**

---

**Cross-quantity dependencies.**

- The in-band home (`dsp/in_band.hpp`) depends on nothing. It is a prerequisite for the SNR-scale home (1: B and the 9.642 dB broadband↔in-band offset) and the noise-floor home (2: the burst noise reference D/row 15, the idle meter row 19 and the MC-DPSK noise bins all measure through it). `band_plan.hpp` feeds the carrier-sense part of 2 and the tone-ACK rows of 8.
- The clock home depends on nothing but needs the continuous RX feed. It unblocks the timing-formula home (5: every timeout becomes an `AudioTime` deadline on one clock, and the three-clock RTO/tone-window split disappears) and faster-than-real-time replay (plan §2 item 3).
