// waveform_selection.hpp - Waveform and rate selection algorithm
//
// Centralized algorithm for selecting waveform mode and code rate
// based on SNR and fading index. Used by both protocol negotiation
// and ModemEngine.

#pragma once

#include "protocol/frame_v2.hpp"  // WaveformMode
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/types.hpp"        // CodeRate

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <string>
#include "ultra/fast_profile.hpp"

namespace ultra {
namespace protocol {

// OFDM "is the wideband waveform viable?" ENTRY floors (in-band SNR, dB), keyed by
// channel class. SINGLE source of truth: both recommendWaveformAndRate() below
// (fading-index-keyed) and connection_policy::selectLadderRung() (enum-keyed)
// reference these, so the OFDM-vs-MC-DPSK entry decision cannot drift between the
// two call sites. Classification thresholds: <0.15 AWGN, <kFadingGoodMax (0.76) Good,
// <1.10 Moderate.
// kOFDMEntryFloorAwgnDb / kOFDMEntryFloorGoodDb are the conservative floors used with
// ULTRA_FAST=0 (the measured floors below apply under ULTRA_FAST).
inline constexpr float kOFDMEntryFloorAwgnDb = 8.0f;    // QPSK R1/4 decodes clean at AWGN 8
inline constexpr float kOFDMEntryFloorGoodDb = 8.0f;    // measure_ack_fer floor sweep (2 seeds x 150):
                                                        // QPSK R1/4 Good@8 FER 17% (ARQ-viable, ~8x MC-DPSK's delivered rate in this band);
                                                        // Good@6 29/35% = marginal, stays out. Entry lands on the R1/4 floor
                                                        // rung and the PREDICTIVE CLIMB promotes only on measured per-carrier snapshots
                                                        // (no blind R1/2 pick off a stale connect snapshot).
                                                        // QAM8/8PSK R1/4 measured DOMINATED by QPSK R1/2 (equal FER,
                                                        // -33% capacity) — do not add low-rate dense rungs.
inline constexpr float kOFDMEntryFloorModerateDb = 14.0f;
// The AWGN OFDM entry floor consulted by the two entry decisions (recommendWaveformAndRate,
// selectLadderRung). Below the ladder's lowest anchor selectCoherentOFDM already returns QPSK
// R1/4, so lowering it only moves the OFDM-vs-MC-DPSK boundary.
//
// MEASURED FLOOR: the single-frame FER is the wrong reference for an ARQ link that
// chase-combines its resends (measure_ack_fer, single shot, production geometry, 7.3 Hz: QPSK
// R1/4 42 % at 3 dB). The control plane at the edge decodes every acquired descriptor with its 82
// fixed bits pinned (~2 dB, INV-DESC-KNOWN-001), so it needs no extra margin over the data rung.
// GUI gate at a true AWGN 3 dB (readings 2.5-2.8, the OFDM receiver's own LTS estimate 2.9 dB):
// QPSK R1/2 at 550-620 bps, 2 KB in 54-57 s against 207-209 s on MC-DPSK. A true 2 dB sits at the
// boundary (sessions either climb to OFDM or stay); 1 dB stays on MC-DPSK.
// Rig-dependent (a real radio's distortion moves the OFDM waterfall): a member of ULTRA_FAST
// (default on; ULTRA_FAST=0 restores 8 dB). ULTRA_OFDM_FLOOR_AWGN_DB overrides. Read once.
// RE-MEASURED 2026-12-01 on the peak-limited TX (`--tx-model hardware`, the gate's default since
// 2026-11-21; the 2.5 dB above was measured on the old average-level model): forced OFDM against
// forced MC-DPSK, 2 KB, two seeds - dial 1 dB MC-DPSK ahead (201/179 s against 349/206), 3 dB even
// to OFDM (109/82 against 106/111), 5 dB OFDM (53/51 against 101/64), 7 dB OFDM (51/49 against
// 63/64). On that TX the DBPSK CONNECT reads ~dial - 5.45 dB and the OFDM judgment adds the 2.9 dB
// PAPR correction, so the crossover at dial ~3 dB is a judged 0.5 dB. The 2.5 dB floor kept dial
// 3-5 dB links on MC-DPSK (GUI auto, same seeds: dial 4 dB 137 -> 97 s, 5 dB 82 -> 58 s, 2 dB
// 210 -> 145 s with the follow crossing earlier).
inline constexpr float kOFDMEntryFloorAwgnMeasuredDb = 0.5f;
inline float ofdmEntryFloorAwgnDb() {
    static const float v = [] {
        if (const char* e = std::getenv("ULTRA_OFDM_FLOOR_AWGN_DB")) {
            const float f = std::strtof(e, nullptr);
            if (f >= 0.0f && f <= 20.0f) return f;
        }
        return fastProfileEnabled() ? kOFDMEntryFloorAwgnMeasuredDb : kOFDMEntryFloorAwgnDb;
    }();
    return v;
}
// The Good-class OFDM entry floor consulted by the two entry decisions (and the waveform-follow
// pick, which goes through selectLadderRung). As for AWGN, below the ladder's lowest anchor
// selectCoherentOFDM returns QPSK R1/4 anyway, so this moves only the OFDM-vs-MC-DPSK boundary.
//
// MEASURED FLOOR (GUI gate, ITU Good, 32 sessions): the selection SNR at a true 5 dB reads
// 4.5/5.2/6.6/7.8/8.8 dB (p10..p90), so an 8 dB floor sends most marginal sessions to MC-DPSK,
// where they spend minutes before climbing - while OFDM QPSK R1/2 holds at a true 1-5 dB. Floor
// 5 against 8, interleaved: faster at every true SNR from 1 to 5 dB (-11 % at 5 dB, -40 % at
// 3 dB), 32/32 PASS. Below the floor the follow still catches every reading that clears it. A
// member of ULTRA_FAST like the AWGN floor (ULTRA_FAST=0 keeps 8 dB); ULTRA_OFDM_FLOOR_GOOD_DB
// overrides. Read once.
// RE-MEASURED 2026-12-01 on the peak-limited TX (the 5 dB above predates it): forced OFDM against
// forced MC-DPSK on ITU Good, 2 KB, three seeds - dial 0 dB OFDM 488/455/439 s against MC-DPSK
// 542/604/428, 2 dB 442/293/489 against 521/536/1121, 4-8 dB even (152-173 against 113-221). The
// selection value on Good reads ~dial - 3.5 dB at these SNRs (the fading basis included) and the
// OFDM judgment adds 2.9, so a 2 dB floor enters OFDM from dial ~2.5 dB (GUI auto: dial 2 dB
// 565 -> 179 s, 4 dB 182 -> 159 s).
inline constexpr float kOFDMEntryFloorGoodMeasuredDb = 2.0f;
inline float ofdmEntryFloorGoodDb() {
    static const float v = [] {
        if (const char* e = std::getenv("ULTRA_OFDM_FLOOR_GOOD_DB")) {
            const float f = std::strtof(e, nullptr);
            if (f >= 0.0f && f <= 20.0f) return f;
        }
        return fastProfileEnabled() ? kOFDMEntryFloorGoodMeasuredDb : kOFDMEntryFloorGoodDb;
    }();
    return v;
}
// The Poor fading CLASS (fading >= 1.10: fast Doppler / heavy multipath) routes to MC-DPSK,
// NEVER OFDM: coherent OFDM phase tracking breaks on fast fading and the OFDM band is
// coherent-only. An unreachable floor expresses "no OFDM at Poor" in the single source both
// selection paths consult. (An ITU Poor channel usually reads as Good on the fading index and
// does enter OFDM; this floor applies only to readings classified Poor.)
inline constexpr float kOFDMEntryFloorPoorDb = 1.0e9f;

// Fading-class boundaries (combined freq_cv + temporal_cv). Poor (>= kFadingModerateMax)
// routes to MC-DPSK upstream (kOFDMEntryFloorPoorDb), so the coherent OFDM ladder below
// only ever classifies AWGN / GOOD / MODERATE.
//
// Cluster centers, ground-truth-labeled by the OTASim ITU channel model in use
// (app.cpp fading calibration + docs/CONNECT_ENTRY_CALIBRATION_2026_07_03.md, the
// 48-entry MPG@20 dial-Good ledger): ITU Good clusters ~0.62, ITU Moderate ~0.90.
inline constexpr float kFadingCenterGood = 0.62f;
inline constexpr float kFadingCenterModerate = 0.90f;

inline constexpr float kFadingAwgnMax = 0.15f;
// Good<->Moderate boundary = the maximum-likelihood midpoint of the Good and Moderate
// cluster centers (equal-variance Gaussian => a reading joins the NEARER center) —
// DERIVED from the calibration, not hand-tuned. A boundary near the Good center (0.62)
// gives a true-Good channel ~zero margin: its upper-tail readings (measured to 0.74,
// sigma 0.129) tip into Moderate -> the ladder's sparse Moderate column -> QPSK R1/4
// (BUG-MPG20-OVER-DEMOTE-R14). The misclassification cost is ASYMMETRIC —
// false-Moderate = minutes of low-rung crawl, false-Good = one ~16 s group before the
// crater-demote — which justifies the boundary sitting AT LEAST at the ML midpoint.
// 0.76 clears the ledger's Good max (0.74) while keeping real Moderate (center 0.90)
// correctly classified. (isFading()/isHighThroughputOFDM keep their own 0.65
// "significant-fading present"/conservative-window gate — a different question than
// the class label.)
inline constexpr float kFadingGoodMax = (kFadingCenterGood + kFadingCenterModerate) * 0.5f;  // 0.76
inline constexpr float kFadingModerateMax = 1.10f;
// The WAVEFORM FOLLOW's OFDM floors (the up-crossing in a session): 2.5 / 5 dB, the entry floors as
// validated through 2026-11-23 on the session's DPSK DATA-scale readings (Connection::sessionLadderPick).
// The entry floors above were re-measured 2026-12-02 on the CONNECT's control-frame reading; the
// follow judged against them crossed at dial ~0 dB, so it keeps its own until its crossover is
// measured on one scale with the entry's. Returned as the shift over the active entry floor for the
// class (0 with ULTRA_FAST=0, where both are 8 dB).
inline constexpr float kOFDMFollowFloorAwgnDb = 2.5f;
inline constexpr float kOFDMFollowFloorGoodDb = 5.0f;
inline float ofdmFollowFloorShiftDb(float fading_index) {
    if (!fastProfileEnabled()) return 0.0f;
    if (fading_index < kFadingAwgnMax) return std::max(0.0f, kOFDMFollowFloorAwgnDb - ofdmEntryFloorAwgnDb());
    if (fading_index < kFadingGoodMax) return std::max(0.0f, kOFDMFollowFloorGoodDb - ofdmEntryFloorGoodDb());
    return 0.0f;
}

enum class FadingClass { AWGN = 0, GOOD = 1, MODERATE = 2 };
inline FadingClass classifyFading(float fading_index) {
    if (fading_index < kFadingAwgnMax) return FadingClass::AWGN;
    if (fading_index < kFadingGoodMax) return FadingClass::GOOD;
    return FadingClass::MODERATE;
}

// A rung whose per-class auto-select SNR anchor is this value is "never auto-selected
// on that fading class" — still reachable via ULTRA_FORCE_DATA_MOD/RATE for measurement.
inline constexpr float kRungDisabledDb = 1.0e9f;

// Waveform + rate recommendation
struct WaveformRecommendation {
    WaveformMode waveform;
    CodeRate rate;
    float estimated_throughput_bps;
};

inline constexpr float kAnyFadingIndex = 1000.0f;
inline constexpr float kNoRateSnrDb = 1000.0f;
inline constexpr uint32_t kOFDMWideSampleRate = 48000;
inline constexpr uint32_t kOFDMWideSymbolSamples = 1024 + 128;
inline constexpr uint32_t kOFDMWideCarriers = 59;

// Per-rate METADATA only — selection is the coherent ladder below, not per-rate gates.
// Kept for frame sizing (info/coded bits, cw count) and the adaptive climb/drop
// (next/previousOFDMRateDescriptor walk these by code_rate).
struct OFDMCodeRateDescriptor {
    CodeRate rate = CodeRate::R1_4;
    float code_rate = 0.25f;
    uint32_t info_bits_per_codeword = 162;
    uint32_t coded_bits_per_codeword = v2::LDPC_CODEWORD_BITS;
    int wide_cw_count = v2::kDefaultFixedFrameCodewords;
};

inline constexpr std::array<OFDMCodeRateDescriptor, 5> kOFDMCodeRateDescriptors{{
    // rate           code_rate    K    coded                    cw
    {CodeRate::R1_4, 0.25f,       162, v2::LDPC_CODEWORD_BITS, v2::kDefaultFixedFrameCodewords},
    {CodeRate::R1_2, 0.50f,       324, v2::LDPC_CODEWORD_BITS, 8},
    {CodeRate::R2_3, 2.0f / 3.0f, 432, v2::LDPC_CODEWORD_BITS, 8},
    {CodeRate::R3_4, 0.75f,       486, v2::LDPC_CODEWORD_BITS, 8},
    {CodeRate::R5_6, 5.0f / 6.0f, 540, v2::LDPC_CODEWORD_BITS, 8},
}};

inline const OFDMCodeRateDescriptor* ofdmCodeRateDescriptor(CodeRate rate) {
    for (const auto& descriptor : kOFDMCodeRateDescriptors) {
        if (descriptor.rate == rate) {
            return &descriptor;
        }
    }
    return nullptr;
}

inline const OFDMCodeRateDescriptor& fallbackOFDMCodeRateDescriptor() {
    return kOFDMCodeRateDescriptors.front();
}

// ============================================================================
// COHERENT OFDM RATE LADDER — the single source of truth for auto (mod, rate)
// selection.
//
// The OFDM band is coherent-only (differential retired to MC-DPSK). One ordered
// ladder of (modulation, code-rate) rungs, each with a per-fading-class minimum
// in-band SNR "anchor" (dB). recommendDataMode() walks it HIGH throughput → LOW
// and picks the first rung the (snr, fading_class) clears; the floor rung
// (QPSK R1/4) anchors at the OFDM entry floors, so once OFDM is selected at all it
// always qualifies. Anchors come from MEASUREMENT, not hand-tuning — see
// docs/RATE_LADDER_ANCHORS.md. kRungDisabledDb = not auto-selected yet (forceable).
// ============================================================================
struct CoherentRung {
    Modulation mod;
    CodeRate rate;
    float min_snr_db[3];  // indexed by FadingClass: [AWGN, GOOD, MODERATE]
    // Usable only with the one-codeword turbo data frame (ULTRA_DATA_FEC=turbo, the ULTRA_FAST
    // default), the PHY on which the rung was measured; with LDPC data frames it is a hole.
    bool turbo_only = false;
};

// A ladder row exists for the active data-frame FEC (see CoherentRung::turbo_only).
inline bool coherentRungUsableWithDataFec(const CoherentRung& row) {
    return !row.turbo_only || v2::ofdmDataFrameFec() == v2::DataFrameFec::TURBO;
}

// OFDM_NARROW ladder (coherent). ONE fading-safe threshold per rung, used for every
// channel class, because (1) a 500 Hz channel fades FLAT (no frequency diversity) and a flat fade
// is invisible to the across-carrier fading index a narrowband handshake measures, so a narrowband
// session cannot tell AWGN, Good and Moderate apart at connect; and (2) its rate is fixed for the
// session (rate adaptation is wideband-only, BUG-NARROW-NO-ADAPT), so a rung that does not hold
// strands the transfer. Measured with measure_ack_fer --waveform narrow --geometry production
// (turbo data frames, 7.3 Hz, 2 seeds x 20 frames per point) after the geometry-normalized TX
// level (BUG-NARROW-TX-LEVEL, ~9 dB on every rung): AWGN 10 % FER points QPSK R1/2 -0.3, R3/4 1.8,
// 8PSK R2/3 5.8, 16QAM R3/4 8.9, 32QAM R2/3 11.8 dB; ITU Good goodput crossovers 8PSK R2/3 5,
// 16QAM R2/3 8, 32QAM R2/3 14 dB; but ITU Moderate holds 16QAM R2/3 at >= 30 % FER and 16QAM R3/4
// / 32QAM at >= 48 % at any SNR measured (0.5 Hz Doppler against 46.7 ms symbols), while 8PSK
// R2/3 reaches 12 % at 18 dB. Each threshold is where the rung's Moderate FER is down to ~10-18 %
// (QPSK R1/2 5 % at 10 dB, R2/3 18 % at 10 and 7 % at 14, R3/4 12 % at 14, 8PSK R2/3 18 % at 14
// and 12 % at 18); the ladder stops at 8PSK R2/3 until narrowband sessions adapt their rate. On
// AWGN and Good this leaves capacity unused (32QAM R2/3 from ~14 dB on Good). The 8PSK rung was
// measured only on the turbo data frame (turbo_only).
inline constexpr CoherentRung kNarrowCoherentLadder[] = {
    // mod              rate            AWGN    GOOD    MODERATE (one column, see above)
    {Modulation::QAM8,  CodeRate::R2_3, {17.0f, 17.0f, 17.0f}, /*turbo_only=*/true},
    {Modulation::QPSK,  CodeRate::R3_4, {15.0f, 15.0f, 15.0f}},
    {Modulation::QPSK,  CodeRate::R2_3, {12.0f, 12.0f, 12.0f}},
    {Modulation::QPSK,  CodeRate::R1_2, {8.0f, 8.0f, 8.0f}},
};

inline constexpr CoherentRung kCoherentLadder[] = {
    // mod              rate            AWGN             GOOD             MODERATE
    {Modulation::QAM16, CodeRate::R3_4, {kRungDisabledDb, kRungDisabledDb, kRungDisabledDb}},
    {Modulation::QAM16, CodeRate::R2_3, {kRungDisabledDb, kRungDisabledDb, kRungDisabledDb}},
    {Modulation::QAM16, CodeRate::R1_2, {kRungDisabledDb, kRungDisabledDb, kRungDisabledDb}},
    {Modulation::QPSK,  CodeRate::R3_4, {15.0f,           20.0f,           kRungDisabledDb}},  // AWGN@15 measure_ack_fer (floor ~12 dB + ~3 margin); Good@20 measured
    {Modulation::QPSK,  CodeRate::R2_3, {12.0f,           15.0f,           20.0f}},            // AWGN@12 measure_ack_fer (floor ~8 dB + ~4 margin); Good@15 measured; MOD@20 measured (moderate R2/3 9/9 PASS @20-24 dB) — a Good/Moderate misclassification costs 1 rung (R3/4->R2/3), not 2
    {Modulation::QPSK,  CodeRate::R1_2, {10.0f,           10.0f,           18.0f}},            // AWGN/Good 10: Good@10 measured + AWGN<=Good monotonicity; MOD 18 unmeasured, likely lower
    {Modulation::QPSK,  CodeRate::R1_4, {kOFDMEntryFloorAwgnDb,            // FLOOR = OFDM entry floors
                                         kOFDMEntryFloorGoodDb,
                                         kOFDMEntryFloorModerateDb}},
};

// ── The production coherent ladder ─────────────────
// The coherent 8PSK (QAM8) rungs ALONGSIDE the 16QAM and higher rungs. 8PSK: constant
// envelope (immune to the cheap-card compression that craters 16QAM above drive
// ~0.70), +3.6 dB-over-QPSK margin (vs 16QAM's ~+7) = the sweet spot between
// 16QAM R1/2 and R2/3; cw12 normalizes frames to ~1272 ms. The fading DD tracker is
// channel-adaptive (BUG-8PSK-001). Anchors are measured where noted per row, otherwise
// geometry estimates (QPSK anchor + constellation distance) — refine by measurement.
// (kCoherentLadder above is the QPSK-only table; it remains the connect-time
// reference for the QPSK anchors.)

inline constexpr CoherentRung kCoherentLadderPsk8Exp[] = {
    // mod              rate            AWGN             GOOD             MODERATE
    // 32QAM R2/3 and 16QAM R3/4 (TURBO ONLY). Measured on the turbo PHY
    // (measure_ack_fer, production geometry, 3 seeds x 40 frames; FER %):
    //                 AWGN 50 % point    ITU Good  20 / 22 / 24 / 26 / 28    Moderate 24 / 28 / 32
    //   16QAM R2/3        11.7 dB                   8 /  2 /  0 /  0 /  0          14 /  6 /  2
    //   16QAM R3/4        13.0                     22 / 12 /  5 /  2 /  1          27 / 15 /  6
    //   32QAM R2/3        15.6 (cw16)              36 / 20 / 12 /  2 /  0          38 / 22 / 15
    // Delivered bits per carrier, bits x (1 - FER), on Good: 32QAM R2/3 ties 16QAM R2/3 at 22 dB
    // and leads by 15 % at 24, 21 % at 26, 25 % from 28; 16QAM R3/4 never beats both neighbours
    // there, but is the AWGN rung between ~14 and ~17 dB. On Moderate both lose to 16QAM R2/3
    // below ~28 dB (5-10 % error floors). GUI gate, forced, AWGN 25 dB, 21 KB: 16QAM R2/3 3600,
    // 16QAM R3/4 4270, 32QAM R2/3 (cw8) 4390 bps. The rate controllers (RX authority: start at
    // QPSK R1/2, climb on measured frames) use these rows only to know the rungs exist. The Good
    // anchors matter only for a CONNECT-time pick without RX authority, and sit above 16QAM
    // R2/3's 26.0 so that pick is unchanged below 27 dB: each rung loses <= 2 % of Good frames
    // there. AWGN and Moderate stay disabled for the classifier hazard documented below.
    // 64QAM R2/3 and R3/4 (TURBO ONLY, cw16). measure_ack_fer, production geometry,
    // 3 seeds x 20 frames: AWGN 50 % points 16QAM R2/3 9.7, 32QAM R2/3 13.3, 64QAM R2/3 14.6,
    // 64QAM R3/4 15.9 dB (the harness's scale); ITU Good 16QAM R2/3 12.1, 64QAM R2/3 18.8, R3/4
    // 20.0 dB with error floors (pass at 30-32 dB: 88 % / 83 %). Delivered bits per carrier on
    // Good at 26 dB: 64QAM R2/3 3.47 vs 32QAM R2/3 3.27; R3/4 pays only above ~30 dB there. Like
    // 32QAM, the rows exist for the rate controllers (RX authority climbs on measured EVM); the
    // Good anchors sit above 32QAM's 28 so the CONNECT-time pick is unchanged below 30 dB.
    {Modulation::QAM64, CodeRate::R3_4, {kRungDisabledDb, 32.0f,           kRungDisabledDb}, true},
    {Modulation::QAM64, CodeRate::R2_3, {kRungDisabledDb, 30.0f,           kRungDisabledDb}, true},
    {Modulation::QAM32, CodeRate::R2_3, {kRungDisabledDb, 28.0f,           kRungDisabledDb}, true},
    {Modulation::QAM16, CodeRate::R3_4, {kRungDisabledDb, 27.0f,           kRungDisabledDb}, true},
    {Modulation::QAM16, CodeRate::R2_3, {kRungDisabledDb, 26.0f,           kRungDisabledDb}},  // GOOD 26.0: at 20 dB this rung measures 51.4% FER on ITU Good and never overtakes 8PSK R2/3 in 16-24 dB (delivered @20 1890 vs 2450; @24 2700 vs 2754); anchoring it lower selects a rung that fails half its frames (crater/demote churn). 26.0 is EXTRAPOLATED above the highest measured point where 8PSK still wins (the curves converge) — re-measure above 24 dB before trusting it. AWGN column DELIBERATELY DISABLED although the rung works on AWGN (forced 16QAM R2/3 on OTASim AWGN passes at dials 12-20 with zero craters, +33.7% over 8PSK R2/3 at 20 dB): the HAZARD IS THE CLASSIFIER, NOT THE RUNG — a calm fading stretch can classify AWGN (BUG-FADING-INDEX-BLIND) and unlock a rung that fails half its frames on Good. UNLOCK CONDITION: a trustworthy sustained-AWGN classification (or an effective-SINR/PER selector that predicts PER from the measured per-carrier grid instead of a channel-class label). Reproduce: ULTRA_FORCE_DATA_MOD=QAM16 ULTRA_FORCE_DATA_RATE=R2_3 ULTRA_LOCK_RATE=1 tools/gui_qso_scenario.sh --channel awgn --snr-db 12 --expect-mod 16QAM --expect-rate R2/3.
    {Modulation::QAM8,  CodeRate::R3_4, {kRungDisabledDb, kRungDisabledDb, kRungDisabledDb}},  // KEEP DISABLED — DOMINATED: on the turbo PHY it decodes on fading (ITU Good 24/13/7/2 % FER at 16/18/20/22 dB, Moderate 25 % at 20) but 16QAM R2/3 delivers more at every swept SNR on both (Good 20 dB: 2.45 vs 2.09 bits per carrier). Its AWGN-only anchor also exposes it to the classifier hazard above (a calm fading stretch classifying AWGN). docs/FADING_ANCHOR_MEASUREMENT_2026_07_26.md. Forceable for measurement.
    {Modulation::QAM8,  CodeRate::R2_3, {16.0f,           17.0f,           kRungDisabledDb}},  // GOOD 17.0 (MEASURED): the anchor sits at the THROUGHPUT CROSSOVER, not the FER<=10% floor -- a denser rung carrying more retx still wins while rate x (1-FER) is higher. Swept on ITU Good (= MPG), delivered bps: @16 QPSK R3/4 1686 vs 8PSK R2/3 1499; @18 1914 vs 2106; @20 2066 vs 2450; @22 2096 vs 2673; @24 2111 vs 2754. Interpolated crossover 17.0 dB, and 8PSK R2/3 wins at every higher swept point. Only the GOOD column is measured; AWGN 16.0 is a geometry estimate (QPSK R2/3 anchor +3.6 dB).
    {Modulation::QAM16, CodeRate::R1_2, {kRungDisabledDb, kRungDisabledDb, kRungDisabledDb}},  // DISABLED although NOT dominated: ITU Good @20, 4 seeds x 100 frames, 16QAM R1/2 passes 87.2% vs 8PSK R2/3 82.2% at identical eta=2.0 (R1/2 buys more FEC margin than the denser constellation costs). It stays disabled because the PREDICTIVE CLIMB jumps idx 3 -> 7 purely because 7 > 5 and parks the link there; re-enabling requires fixing the climb.
    {Modulation::QPSK,  CodeRate::R3_4, {15.0f,           20.0f,           kRungDisabledDb}},
    {Modulation::QPSK,  CodeRate::R2_3, {12.0f,           15.0f,           20.0f}},
    {Modulation::QPSK,  CodeRate::R1_2, {10.0f,           10.0f,           18.0f}},
    {Modulation::QPSK,  CodeRate::R1_4, {kOFDMEntryFloorAwgnDb,
                                         kOFDMEntryFloorGoodDb,
                                         kOFDMEntryFloorModerateDb}},
};

struct CoherentPick {
    Modulation mod;
    CodeRate rate;
};

// Highest ladder rung whose per-class anchor the (snr, fading) clears. Falls back
// to the QPSK R1/4 floor (the last entry always qualifies once above the entry floor).
// The connect-time narrowband pick: the highest kNarrowCoherentLadder rung the SNR clears, else
// QPSK R1/4. Poor fading (which the narrowband index can still flag through time variation) keeps
// the R1/4 floor.
inline CoherentPick selectNarrowCoherentOFDM(float snr_db, float fading_index) {
    if (fading_index >= kFadingModerateMax) {
        return {Modulation::QPSK, CodeRate::R1_4};
    }
    for (const auto& row : kNarrowCoherentLadder) {
        if (!coherentRungUsableWithDataFec(row)) continue;
        if (snr_db >= row.min_snr_db[0]) {
            return {row.mod, row.rate};
        }
    }
    return {Modulation::QPSK, CodeRate::R1_4};
}

inline CoherentPick selectCoherentOFDM(float snr_db, float fading_index) {
    // Poor (>= kFadingModerateMax) routes to MC-DPSK upstream and OFDM is never
    // selected there; hold the QPSK R1/4 floor defensively if ever reached.
    if (fading_index >= kFadingModerateMax) {
        return {Modulation::QPSK, CodeRate::R1_4};
    }
    const int cls = static_cast<int>(classifyFading(fading_index));
    for (const auto& rung : kCoherentLadderPsk8Exp) {
        if (!coherentRungUsableWithDataFec(rung)) continue;
        if (snr_db >= rung.min_snr_db[cls]) {
            return {rung.mod, rung.rate};
        }
    }
    return {Modulation::QPSK, CodeRate::R1_4};
}

// ═══════════ RX-AUTHORITY canonical rung index ═══════════
// A WIRE-STABLE absolute index for every coherent wideband (mod, rate) rung —
// knob-INDEPENDENT (unlike a ladder-array index, which reorders across the three
// ladder variants) and NOT LadderRungId (a 3-bit waveform-level id; the whole
// coherent family collapses to one value there). Carried in the tone-burst ACK's
// reinterpreted [rate_hint|rung_cmd] bits (RX authority): the
// RECEIVER measures the channel and commands the sender's next rung outright
// (single decision-maker, sitting where the information is). 0 = no command.
// Values fit 5 bits (1..31).
enum : uint8_t {
    kRungIdxNone = 0,
    kRungIdxQpskR14 = 1,
    kRungIdxQpskR12 = 2,
    kRungIdxQpskR23 = 3,
    kRungIdxQpskR34 = 4,
    kRungIdxQam8R23 = 5,
    kRungIdxQam8R34 = 6,
    kRungIdxQam16R12 = 7,
    kRungIdxQam16R23 = 8,
    kRungIdxQam16R34 = 9,
    kRungIdxQam32R23 = 10,  // turbo only; rectangular 4 x 8 32QAM, cw16
    kRungIdxQam64R23 = 11,  // turbo only; square 64QAM, cw16
    kRungIdxQam64R34 = 12,  // turbo only
    kRungIdxCount = 13,  // first unassigned
};

// The authority field is five bits wide while canonical rung indices occupy only the
// low nibble. Bit 4 marks the bounded R1/2->R2/3 startup command as a one-shot physical
// probe. An upgraded sender rolls back before retransmitting if that probe receives no
// ACK; an older sender safely ignores the out-of-range value.
inline constexpr uint8_t kRungAuthorityStartupProbeFlag = 0x10;
inline constexpr uint8_t kRungAuthorityIndexMask = 0x0F;
static_assert(kRungIdxCount <= kRungAuthorityStartupProbeFlag,
              "canonical rung indices must fit below the startup-probe flag");

// (mod, rate) -> canonical index; kRungIdxNone when the pair is not a coherent rung.
inline uint8_t coherentRungIndexFor(Modulation mod, CodeRate rate) {
    if (mod == Modulation::QPSK) {
        switch (rate) {
            case CodeRate::R1_4: return kRungIdxQpskR14;
            case CodeRate::R1_2: return kRungIdxQpskR12;
            case CodeRate::R2_3: return kRungIdxQpskR23;
            case CodeRate::R3_4: return kRungIdxQpskR34;
            default: return kRungIdxNone;
        }
    }
    if (mod == Modulation::QAM8) {
        if (rate == CodeRate::R2_3) return kRungIdxQam8R23;
        if (rate == CodeRate::R3_4) return kRungIdxQam8R34;
        return kRungIdxNone;
    }
    if (mod == Modulation::QAM16) {
        if (rate == CodeRate::R1_2) return kRungIdxQam16R12;
        if (rate == CodeRate::R2_3) return kRungIdxQam16R23;
        if (rate == CodeRate::R3_4) return kRungIdxQam16R34;
        return kRungIdxNone;
    }
    if (mod == Modulation::QAM32 && rate == CodeRate::R2_3) return kRungIdxQam32R23;
    if (mod == Modulation::QAM64 && rate == CodeRate::R2_3) return kRungIdxQam64R23;
    if (mod == Modulation::QAM64 && rate == CodeRate::R3_4) return kRungIdxQam64R34;
    return kRungIdxNone;
}

// canonical index -> (mod, rate); QPSK R1/4 floor for anything unknown.
inline CoherentPick coherentRungFromIndex(uint8_t idx) {
    switch (idx) {
        case kRungIdxQpskR14: return {Modulation::QPSK, CodeRate::R1_4};
        case kRungIdxQpskR12: return {Modulation::QPSK, CodeRate::R1_2};
        case kRungIdxQpskR23: return {Modulation::QPSK, CodeRate::R2_3};
        case kRungIdxQpskR34: return {Modulation::QPSK, CodeRate::R3_4};
        case kRungIdxQam8R23: return {Modulation::QAM8, CodeRate::R2_3};
        case kRungIdxQam8R34: return {Modulation::QAM8, CodeRate::R3_4};
        case kRungIdxQam16R12: return {Modulation::QAM16, CodeRate::R1_2};
        case kRungIdxQam16R23: return {Modulation::QAM16, CodeRate::R2_3};
        case kRungIdxQam16R34: return {Modulation::QAM16, CodeRate::R3_4};
        case kRungIdxQam32R23: return {Modulation::QAM32, CodeRate::R2_3};
        case kRungIdxQam64R23: return {Modulation::QAM64, CodeRate::R2_3};
        case kRungIdxQam64R34: return {Modulation::QAM64, CodeRate::R3_4};
        default: return {Modulation::QPSK, CodeRate::R1_4};
    }
}

// Parse the live measurement overrides atomically.  A present-but-invalid field makes
// the whole environment profile malformed: accepting the other half would silently turn
// a typo into a different physical experiment.  A valid field with the other field
// UNSET remains a supported partial override; its complement is selected automatically.
struct EnvironmentForcedDataProfile {
    Modulation modulation = Modulation::AUTO;
    CodeRate code_rate = CodeRate::AUTO;
    bool modulation_present = false;
    bool code_rate_present = false;
    bool malformed = false;

    bool forced() const {
        return !malformed &&
               (modulation != Modulation::AUTO || code_rate != CodeRate::AUTO);
    }
};

inline EnvironmentForcedDataProfile forcedDataProfileFromEnvironment() {
    EnvironmentForcedDataProfile profile;
    if (const char* env = std::getenv("ULTRA_FORCE_DATA_MOD")) {
        profile.modulation_present = true;
        const std::string s(env);
        if      (s == "DBPSK")                  profile.modulation = Modulation::DBPSK;
        else if (s == "BPSK")                   profile.modulation = Modulation::BPSK;
        else if (s == "DQPSK")                  profile.modulation = Modulation::DQPSK;
        else if (s == "QPSK")                   profile.modulation = Modulation::QPSK;
        else if (s == "D8PSK")                  profile.modulation = Modulation::D8PSK;
        else if (s == "QAM8" || s == "8PSK")   profile.modulation = Modulation::QAM8;
        else if (s == "QAM16" || s == "16QAM") profile.modulation = Modulation::QAM16;
        else if (s == "QAM32" || s == "32QAM") profile.modulation = Modulation::QAM32;
        else if (s == "QAM64" || s == "64QAM") profile.modulation = Modulation::QAM64;
        else                                      profile.malformed = true;
    }
    if (const char* env = std::getenv("ULTRA_FORCE_DATA_RATE")) {
        profile.code_rate_present = true;
        const std::string s(env);
        if      (s == "R1_4" || s == "r1_4") profile.code_rate = CodeRate::R1_4;
        else if (s == "R1_3" || s == "r1_3") profile.code_rate = CodeRate::R1_3;
        else if (s == "R1_2" || s == "r1_2") profile.code_rate = CodeRate::R1_2;
        else if (s == "R2_3" || s == "r2_3") profile.code_rate = CodeRate::R2_3;
        else if (s == "R3_4" || s == "r3_4") profile.code_rate = CodeRate::R3_4;
        else if (s == "R5_6" || s == "r5_6") profile.code_rate = CodeRate::R5_6;
        else                                    profile.malformed = true;
    }
    if (profile.malformed) {
        // Fail the environment override as one unit; never preserve a valid half next
        // to a typo.  Callers that own logging can diagnose presence/malformed explicitly.
        profile.modulation = Modulation::AUTO;
        profile.code_rate = CodeRate::AUTO;
    }
    return profile;
}

inline Modulation forcedDataModulationFromEnvironment() {
    return forcedDataProfileFromEnvironment().modulation;
}

inline CodeRate forcedDataCodeRateFromEnvironment() {
    return forcedDataProfileFromEnvironment().code_rate;
}

inline bool environmentForcesDataProfile() {
    return forcedDataProfileFromEnvironment().forced();
}

// The first coherent group runs at QPSK R1/2 (capRxAuthorityInitialRung). At 20-25 dB the
// QPSK R1/2 first group supported the pick in 243/243 GUI sessions (~3-5 s per session,
// BUG-ENTRY-PROBE-COST); on the rig, MPG@20 transfers that started at R3/4 left every first
// group incomplete.
// The CONNECT measurement is made on MC-DPSK and does not predict the first
// coherent-OFDM payload margin reliably on a fading channel.  RX authority has
// no coherent observations yet, so its automatic bootstrap is deliberately the
// proven QPSK R1/2 rung; the first real OFDM group then hands control to the
// measured-outcome ladder.  An already-resolved operator force bypasses this cap.
inline CoherentPick capRxAuthorityInitialRung(Modulation mod,
                                              CodeRate rate,
                                              bool authority_enabled,
                                              bool operator_forced = false) {
    if (!authority_enabled || operator_forced) return {mod, rate};
    const uint8_t idx = coherentRungIndexFor(mod, rate);
    if (idx == kRungIdxNone || idx <= kRungIdxQpskR12) return {mod, rate};
    return {Modulation::QPSK, CodeRate::R1_2};
}

// A commanded rung is obeyable only if the LOCAL ladder knows it (the data FEC may
// differ across ends): clamp defensively rather than transmit a rung the local
// tables never validated.
inline bool coherentRungLocallyEnabled(Modulation mod, CodeRate rate) {
    for (const auto& rung : kCoherentLadderPsk8Exp) {
        if (rung.mod == mod && rung.rate == rate) {
            if (!coherentRungUsableWithDataFec(rung)) return false;
            for (int c = 0; c < 3; ++c) {
                if (rung.min_snr_db[c] < kRungDisabledDb) return true;
            }
            return false;  // fully-disabled row = placeholder, not selectable
        }
    }
    return false;
}

// ── RADIO-AGNOSTIC EVM-USABLE RUNG FLOORS (EVM demote authority) ──────────
// The decision-directed EVM SNR estimator (src/ofdm/demodulator_impl.hpp) measures
// the scatter of the equalized constellation around its hard decisions — it reads
// USABLE (post-equalizer, demod-domain) SNR, is CONSTANT-FREE, and CANNOT INFLATE
// (a gain-corrected error power can only grow as the channel worsens). That makes it
// radio-agnostic by construction: no per-soundcard reference level, no hardware-loss
// offset. The +8.70 dB kOfdmLegacyAnchorScaleOffsetDb marks the OFDM broadband
// estimator up to the dial/channel scale the legacy anchors assume, which can over-commit
// (a rig WGN@20 reading of 14.1 becomes 22.8 → selects 16QAM R2/3, a rung the real
// ~15 dB usable channel cannot hold). EVM reads the ~15 directly.
//
// These per-rung floors are the EVM-median at which each rung reached FULL goodput on
// the OTASim AWGN forced-rung sweep:
//   QPSK R2/3 9.4 · QPSK R3/4 12.5 · 8PSK R2/3 13.7 · 16QAM R1/2 14.9 · 16QAM R2/3 16.7.
// Measured rungs are exact; the two unmeasured rungs (QAM8 R3/4, QAM16 R3/4 — both
// currently ladder holes) interpolate/extrapolate CONSERVATIVELY (a HIGHER floor
// demotes SOONER, the safe direction for a demote-only clamp). USABLE dB throughout —
// do NOT add any dial/hardware offset. Because EVM saturates at the demod ceiling
// (QPSK ~16, 16QAM ~20), this is a DEMOTE authority (clamp cmd DOWN), never a climb
// input. kRungDisabledDb for a non-rung index.
inline float evmUsableFloorDbForRung(uint8_t rung_idx) {
    switch (rung_idx) {
        case kRungIdxQpskR14:  return 6.5f;   // unmeasured; more robust than R1/2
        case kRungIdxQpskR12:  return 8.5f;   // fail@dial8, pass@dial10 (EVM 9.4)
        case kRungIdxQpskR23:  return 9.4f;   // measured
        case kRungIdxQpskR34:  return 12.5f;  // measured (dial13 11.9 partial→dial15 13.7 clean)
        case kRungIdxQam8R23:  return 13.7f;  // measured
        case kRungIdxQam8R34:  return 15.5f;  // interp 8PSK R2/3(13.7)↔16QAM R2/3(16.7)
        case kRungIdxQam16R12: return 14.9f;  // measured (13.3 partial)
        case kRungIdxQam16R23: return 16.7f;  // measured
        case kRungIdxQam16R34: return 19.5f;  // extrap above 16QAM R2/3
        case kRungIdxQam32R23: return 20.5f;  // 16QAM R2/3 + 3.8 (the measured EVM-threshold spacing)
        default: return kRungDisabledDb;
    }
}

// Hold margin (dB) below a rung's EVM-usable floor before the demote fires — a single
// group's usable EVM must be clearly (≥ this) under the floor, damping boundary thrash.
// A modest fraction of the ~3 dB inter-rung EVM spacing measured on the sweep.
inline constexpr float kEvmDemoteHoldMarginDb = 1.0f;

// Highest canonical rung whose EVM-usable floor the measured usable EVM clears (with
// a hold margin so a single noisy read does not thrash the boundary). Demote-only:
// the caller clamps cmd = min(cmd, this). Floors at QPSK R1/4 (the lowest rung — the
// clamp never strands below it). Walks top-down; the first index whose floor clears
// is the most permissive supportable rung.
inline uint8_t highestRungSupportedByEvm(float evm_db, float hold_margin_db) {
    for (uint8_t r = kRungIdxCount - 1; r > kRungIdxQpskR14; --r) {
        if (evm_db >= evmUsableFloorDbForRung(r) - hold_margin_db) return r;
    }
    return kRungIdxQpskR14;
}

// ============================================================================
// MEASURED FER-FLOOR ANCHORS — a SECOND anchor table, deliberately separate.
// ============================================================================
//
// WHY A SECOND TABLE EXISTS. `min_snr_db` in the ladders is a LADDER-SELECTION
// threshold, and by design it is NOT the decodability floor: the 8PSK R2/3 Good anchor
// sits at the THROUGHPUT CROSSOVER, not the FER<=10% floor — where a denser rung
// carrying more retransmissions still wins on delivered bps.
//
// That is right for CHOOSING a rung, and wrong for answering "will this rung DECODE":
// a crossover constant fed to a decodability question is optimistic by exactly the gap
// (the Good column has 8PSK R2/3 at 17.0 dB while QPSK R3/4 needs 20.0 — a denser
// constellation at HIGHER spectral efficiency requiring LESS SNR, which is not a decode
// floor). This table holds the decode floors.
//
// VALUES: the SNR at which each rung first reaches <=10% FER, measured with
// tools/measure_ack_fer over 9 rungs x {AWGN, Good, Moderate} x SNR 6-28 dB step 2 x
// seeds {7,11} x n=40 (n=80 per point). Provenance is the frame path at LONG CP.
//
// kRungDisabledDb means "no swept SNR in 6-28 dB reached 10% FER", which is the honest
// entry for every Moderate cell — Moderate has an SNR-INDEPENDENT FER FLOOR (QPSK R1/2
// bottoms at ~14% near 12 dB and plateaus ~19% out to 28 dB). A disabled entry makes the
// predictor REFUSE the rung, which is the correct conservative answer: on that class no
// rung is predicted to hold a 10% target at any SNR we can measure.
inline constexpr CoherentRung kMeasuredFerFloor[] = {
    // mod              rate             AWGN   GOOD             MODERATE
    {Modulation::QPSK,  CodeRate::R1_4, { 6.0f, 12.0f,           kRungDisabledDb}},
    {Modulation::QPSK,  CodeRate::R1_2, { 6.0f, 14.0f,           kRungDisabledDb}},
    {Modulation::QPSK,  CodeRate::R2_3, { 8.0f, 16.0f,           kRungDisabledDb}},
    {Modulation::QPSK,  CodeRate::R3_4, { 8.0f, 20.0f,           kRungDisabledDb}},
    {Modulation::QAM8,  CodeRate::R2_3, {14.0f, 22.0f,           kRungDisabledDb}},
    {Modulation::QAM8,  CodeRate::R3_4, {14.0f, kRungDisabledDb, kRungDisabledDb}},
    {Modulation::QAM16, CodeRate::R1_2, {14.0f, 20.0f,           kRungDisabledDb}},
    {Modulation::QAM16, CodeRate::R2_3, {16.0f, kRungDisabledDb, kRungDisabledDb}},
    {Modulation::QAM16, CodeRate::R3_4, {16.0f, kRungDisabledDb, kRungDisabledDb}},
};

// KEEPER (docs/REMOVAL_BACKLOG.md R12 anti-footgun): the FER-floor lookup survives the
// removal of the predictor that used to call it. A never-reached cell returns
// kRungDisabledDb so a caller refuses the rung rather than borrowing a more permissive
// class's number — borrowing is precisely how the class-blind minimum became
// AWGN-calibrated on every channel.
inline float rungFerFloorDb(Modulation mod, CodeRate rate, float fading_index) {
    const int cls = static_cast<int>(classifyFading(fading_index));
    for (const auto& r : kMeasuredFerFloor) {
        if (r.mod == mod && r.rate == rate) {
            return r.min_snr_db[cls];
        }
    }
    return kRungDisabledDb;
}

// "Will this rung DECODE" is the wrong question for rate selection: the bar is LOWER for
// lower-efficiency rungs, so a decodability predictor hands back QPSK R3/4 (2066 bps @20) in
// place of 8PSK R2/3 (2450 incl. craters). No rate selector consumes these floors.
//
// KEPT deliberately (do not remove these while cleaning): kMeasuredFerFloor / rungFerFloorDb
// above — real data at n=80/point across 9 rungs x 3 classes, pinned by
// test_waveform_policy.cpp, and the right source to fit a PER-CLASS theta_r for the latent
// controller, whose table is currently ITU-Good-only.

// Nearest locally-enabled rung at or below idx (canonical order is monotone in
// speed), kRungIdxNone if nothing at/below is enabled. EVERY consumer of rung
// INDEX ARITHMETIC must snap through this: raw index steps (cur-2 strides,
// down-limits) are blind to anchor-table holes: a demote that lands on a disabled
// rung (e.g. QAM8 R3/4) is refused by the sender's enabled-guard, and the link keeps
// re-cratering the current rung with a correct DOWN verdict standing the whole time.
inline uint8_t snapRungIndexDownToEnabled(uint8_t idx) {
    if (idx >= kRungIdxCount) idx = kRungIdxCount - 1;
    for (int i = static_cast<int>(idx); i >= kRungIdxQpskR14; --i) {
        const CoherentPick p = coherentRungFromIndex(static_cast<uint8_t>(i));
        if (coherentRungLocallyEnabled(p.mod, p.rate)) return static_cast<uint8_t>(i);
    }
    return kRungIdxNone;
}
// First ENABLED rung strictly above idx, or kRungIdxNone: the climb's mirror of
// snapRungIndexDownToEnabled (disabled anchor rows are HOLES; raw arithmetic on rung indices is a
// known deadlock source).
inline uint8_t snapRungIndexUpToEnabled(uint8_t idx) {
    for (int r = static_cast<int>(idx) + 1; r < static_cast<int>(kRungIdxCount); ++r) {
        const CoherentPick p = coherentRungFromIndex(static_cast<uint8_t>(r));
        if (coherentRungLocallyEnabled(p.mod, p.rate)) return static_cast<uint8_t>(r);
    }
    return kRungIdxNone;
}

// Spectral efficiency of a rung, in information bits per data-carrier symbol:
// modulation bits x code rate. Pure constellation/code geometry — no bench
// constant, no channel assumption, defined for every rung in the family.
inline float rungSpectralEfficiency(uint8_t idx) {
    const CoherentPick p = coherentRungFromIndex(idx);
    return static_cast<float>(getBitsPerSymbol(p.mod)) * getCodeRateValue(p.rate);
}

// GOODPUT BREAK-EVEN DELIVERED FRACTION — the threshold that decides whether a
// lossy group is EVIDENCE THE RUNG IS TOO HIGH, or just the irreducible fading
// loss ARQ exists to absorb.
//
// Derivation (airtime to deliver one payload frame): on rung r with per-group
// delivered fraction f, a frame needs ~1/f transmissions and each transmission
// costs airtime ~1/eta_r, so airtime ~ 1/(f * eta_r). The rung with the larger
// (f * eta) therefore wins on goodput. Comparing the current rung against the
// first ENABLED rung below it, and crediting that lower rung the most optimistic
// f_below = 1 (deliberately conservative: it makes demoting EASIER, never
// harder), staying is right while
//
//     f_cur * eta_cur  >=  1 * eta_below     <=>     f_cur >= eta_below / eta_cur
//
// so the break-even IS the spectral-efficiency ratio of adjacent enabled rungs.
// It is derived from ladder geometry alone, so it is correct for the whole rung
// family by construction and adapts automatically when anchor-table holes move
// the demote target (that is why it snaps through snapRungIndexDownToEnabled —
// the threshold must be measured against the rung we would ACTUALLY land on,
// not idx-1, which may be a hole).
//
// TWO APPROXIMATIONS, IN OPPOSITE DIRECTIONS — stated rather than fudged (a
// correction factor here would be exactly the tuned constant this derivation
// exists to avoid; the rig A/B is the arbiter):
//   (a) Airtime-only. A resend also consumes a share of a half-duplex turnaround,
//       which this ignores => it UNDER-prices staying high. Partly self-limiting:
//       SACK resends ride along in the next burst rather than buying their own
//       turnaround, so the share is amortised, not doubled.
//   (b) f_below = 1. The rung below will not really deliver perfectly, which
//       => OVER-prices demoting.
// (a) and (b) push the threshold opposite ways and partially cancel.
//
// Worked values on the current ladder: 16QAM R2/3 -> 16QAM R1/2 = 0.75 (a 7/8
// group is a WIN and must hold); QPSK R3/4 -> R2/3 = 0.889; QPSK R2/3 -> R1/2
// = 0.75; QPSK R1/2 -> R1/4 = 0.50. Returns 0 at the floor (nothing below to
// demote to, so no delivered fraction can be rung-failure evidence there).
inline float goodputBreakEvenDeliveredFraction(uint8_t cur) {
    if (cur <= kRungIdxQpskR14 || cur >= kRungIdxCount) return 0.0f;
    const uint8_t below = snapRungIndexDownToEnabled(static_cast<uint8_t>(cur - 1));
    if (below == kRungIdxNone || below >= cur) return 0.0f;
    const float eta_cur = rungSpectralEfficiency(cur);
    if (eta_cur <= 0.0f) return 0.0f;
    return rungSpectralEfficiency(below) / eta_cur;
}

// RX-AUTHORITY (always on): the receiver maps its fresh per-group channel
// measurements through the rate selector and commands the sender's next rung on every group ACK
// ([rate_hint|rung_cmd] = one absolute 5-bit rung word); the sender obeys (descriptor commit).

// The stuck-frame escape's one-rung step on the OFDM code-rate ladder (R1/4 < R1/2 < R2/3 < R3/4,
// the rates a coherent rung uses below the modulation steps): the next more robust rate, or `r`
// itself at the floor or off the ladder.
inline CodeRate moreRobustOfdmCodeRate(CodeRate r) {
    switch (r) {
        case CodeRate::R1_2: return CodeRate::R1_4;
        case CodeRate::R2_3: return CodeRate::R1_2;
        case CodeRate::R3_4: return CodeRate::R2_3;
        default: return r;
    }
}

inline float estimateWideOFDMRawBps(Modulation mod, CodeRate rate) {
    const auto* descriptor = ofdmCodeRateDescriptor(rate);
    if (descriptor == nullptr) {
        descriptor = &fallbackOFDMCodeRateDescriptor();
    }
    const int pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(mod, rate);
    const auto bits_per_symbol = static_cast<float>(
        ofdm_link_adaptation::bitsPerOFDMSymbol(
            static_cast<int>(kOFDMWideCarriers), true, pilot_spacing, mod));
    const float symbol_rate =
        static_cast<float>(kOFDMWideSampleRate) / static_cast<float>(kOFDMWideSymbolSamples);
    return bits_per_symbol * symbol_rate * descriptor->code_rate;
}

inline const OFDMCodeRateDescriptor* previousOFDMRateDescriptor(CodeRate rate) {
    const auto* current = ofdmCodeRateDescriptor(rate);
    if (current == nullptr) {
        return nullptr;
    }
    const OFDMCodeRateDescriptor* previous = nullptr;
    for (const auto& descriptor : kOFDMCodeRateDescriptors) {
        if (descriptor.code_rate < current->code_rate &&
            (previous == nullptr || descriptor.code_rate > previous->code_rate)) {
            previous = &descriptor;
        }
    }
    return previous;
}

inline const OFDMCodeRateDescriptor* nextOFDMRateDescriptorToward(CodeRate current_rate,
                                                                  CodeRate target_rate) {
    const auto* current = ofdmCodeRateDescriptor(current_rate);
    const auto* target = ofdmCodeRateDescriptor(target_rate);
    if (current == nullptr || target == nullptr || target->code_rate <= current->code_rate) {
        return current;
    }
    const OFDMCodeRateDescriptor* next = target;
    for (const auto& descriptor : kOFDMCodeRateDescriptors) {
        if (descriptor.code_rate > current->code_rate &&
            descriptor.code_rate < next->code_rate) {
            next = &descriptor;
        }
    }
    return next;
}

inline float ofdmCodeRateValue(CodeRate rate) {
    if (const auto* descriptor = ofdmCodeRateDescriptor(rate)) {
        return descriptor->code_rate;
    }
    return fallbackOFDMCodeRateDescriptor().code_rate;
}

// Rate for the coherent OFDM ladder at (snr, fading). SINGLE SOURCE OF TRUTH for
// rate selection — both recommendDataMode() and recommendWaveformAndRate() use it.
// The thresholds are the ladder anchors (kCoherentLadderPsk8Exp, selectCoherentOFDM).
inline CodeRate selectOFDMCodeRate(float snr_db, float fading_index) {
    return selectCoherentOFDM(snr_db, fading_index).rate;
}

// Initial OFDM rate at handshake bootstrap: start at the LADDER rate for the measured
// (snr, fading) — never above what the ladder supports, but no more conservative either.
// The per-class anchors (kCoherentLadder: AWGN from measure_ack_fer, GOOD measured)
// ARE the measured connect-time reliability for that channel, so the connect-time
// SNR+fading already picks the right starting rung. (A blanket "on fading, pin to R1/2
// and climb" rule would freeze fading channels at R1/2 whenever adaptation is off, even
// where the ladder has a measured R2/3+.)
inline CodeRate capInitialOFDMRate(float snr_db, float fading_index, CodeRate candidate) {
    const CodeRate ladder_rate = selectOFDMCodeRate(snr_db, fading_index);
    return (ofdmCodeRateValue(candidate) < ofdmCodeRateValue(ladder_rate))
               ? candidate
               : ladder_rate;
}

inline CodeRate capInitialOFDMRate(float snr_db,
                                   float fading_index,
                                   CodeRate candidate,
                                   Modulation modulation) {
    // ULTRA_FORCE_DATA_RATE: the operator is probing a specific rung — no demotion.
    if (forcedDataCodeRateFromEnvironment() != CodeRate::AUTO) {
        return candidate;
    }
    // R2/3 entry basis: decouple the ENTRY rate from the Good/Moderate classifier, which is
    // unreliable on real hardware (it coin-flips a genuinely-Good channel between Good and
    // Moderate, dropping the entry from R3/4 to R1/2). On any FADING channel at usable SNR
    // (>=18 dB) start every coherent-QPSK
    // connection at the robust R2/3 basis regardless of the (unreliable) Good-vs-Moderate
    // class, and let the closed-loop adaptive ladder climb to R3/4 on MEASURED headroom.
    //   GATED ON FADING PRESENT (fading_index >= kFadingAwgnMax): on a genuine AWGN channel
    //   there is no fade margin to recover and R3/4 is the measured-correct rung — a blanket
    //   R2/3 pin there is a pure ~11% throughput loss (OTASim AWGN@20: R3/4 2150 vs R2/3 1920
    //   bps). The fading_index cannot split Good from Moderate but it cleanly separates AWGN
    //   (~0) from any fading channel (~0.5), which is exactly the distinction this gate needs.
    // Entry-only: called only from the two initial-mode sites (connection.cpp acceptCall,
    // connection_handlers.cpp handleConnect); the receiver's rate commands are not gated,
    // so R2/3->R3/4 still happens on measured headroom.
    if (modulation == Modulation::QPSK && snr_db >= 18.0f &&
        fading_index >= kFadingAwgnMax) {
        return CodeRate::R2_3;
    }
    // Coherent-only band: modulation no longer changes the cap.
    return capInitialOFDMRate(snr_db, fading_index, candidate);
}

// Recommend waveform and rate based on SNR and fading index
//
// Fading index now combines freq_cv + temporal_cv (Doppler measurement).
// Raw-PHY estimates below use the strict definition
// `data_carriers × bits/sym × sym_rate × code_rate` against the
// production geometry (8-car MC-DPSK; 1024-FFT 59-car OFDM-CHIRP with
// CP=LONG, 1152 samples/symbol; pilots from
// `ofdm_link_adaptation::recommendedPilotSpacing()`).
//
// - Below the class's OFDM entry floor (ofdmEntryFloorAwgnDb / ofdmEntryFloorGoodDb /
//   kOFDMEntryFloorModerateDb; Poor never): MC-DPSK.
// - At or above it: OFDM_CHIRP at the ladder rate (selectOFDMCodeRate).
// The throughput estimates are raw-PHY placeholders, not the selected rung's rate.
//
// Calibrated fading thresholds (kFading*Max, single source above):
//   < 0.15: True AWGN, < 0.76: Good, >= 0.76: Moderate+
inline WaveformRecommendation recommendWaveformAndRate(float snr_db, float fading_index) {
    WaveformRecommendation rec;
    const float ofdm_floor =
        (fading_index < kFadingAwgnMax) ? ofdmEntryFloorAwgnDb() :
        (fading_index < kFadingGoodMax) ? ofdmEntryFloorGoodDb() :
        (fading_index < kFadingModerateMax) ? kOFDMEntryFloorModerateDb : kOFDMEntryFloorPoorDb;

    if (snr_db < ofdm_floor) {
        // Low SNR: MC-DPSK 8 carriers is most robust
        rec.waveform = WaveformMode::MC_DPSK;
        rec.rate = CodeRate::R1_4;
        rec.estimated_throughput_bps = 375.0f;
    }
    else if (fading_index < 0.15f) {
        // True AWGN (no fading)
        rec.waveform = WaveformMode::OFDM_CHIRP;
        rec.rate = selectOFDMCodeRate(snr_db, fading_index);
        rec.estimated_throughput_bps = estimateWideOFDMRawBps(Modulation::DQPSK, rec.rate);
    }
    else if (fading_index < 1.10f) {
        // Good-to-moderate fading: OFDM_CHIRP with extra floor margin vs AWGN.
        rec.waveform = WaveformMode::OFDM_CHIRP;
        rec.rate = selectOFDMCodeRate(snr_db, fading_index);
        rec.estimated_throughput_bps = estimateWideOFDMRawBps(Modulation::DQPSK, rec.rate);
    }
    else {
        // Heavy fading keeps extra margin but still uses the OFDM_CHIRP R1/4 floor.
        rec.waveform = WaveformMode::OFDM_CHIRP;
        rec.rate = selectOFDMCodeRate(snr_db, fading_index);
        rec.estimated_throughput_bps = estimateWideOFDMRawBps(Modulation::DQPSK, rec.rate);
    }

    return rec;
}

// Recommend modulation and code rate for data mode within an established connection
// This is used after waveform negotiation to set the data transmission parameters.
// Uses selectOFDMCodeRate() for rate selection to stay consistent with recommendWaveformAndRate().
//
// For OFDM_CHIRP: the coherent ladder (selectCoherentOFDM) picks modulation and rate.
// For OFDM_NARROW: the narrowband ladder (selectNarrowCoherentOFDM).
// For MC-DPSK: Always DQPSK R1/4
//
inline void recommendDataMode(float snr_db, WaveformMode waveform,
                               Modulation& mod, CodeRate& rate, float fading_index = 0.0f) {
    // Test-only override: ULTRA_FORCE_DATA_MOD / ULTRA_FORCE_DATA_RATE
    // bypass the corresponding automatic choice so we can probe a specific rung on a
    // live channel.  A complete pair short-circuits the selector; a one-field force
    // resolves the unforced half normally instead of returning it uninitialized.
    const EnvironmentForcedDataProfile environment_force =
        forcedDataProfileFromEnvironment();
    const Modulation forced_mod = environment_force.modulation;
    const CodeRate forced_rate = environment_force.code_rate;
    const auto apply_environment_force = [&] {
        if (forced_mod != Modulation::AUTO) {
            mod = forced_mod;
        }
        if (forced_rate != CodeRate::AUTO) {
            rate = forced_rate;
        }
    };
    if (forced_mod != Modulation::AUTO && forced_rate != CodeRate::AUTO) {
        apply_environment_force();
        return;
    }

    // MC-DPSK always uses DQPSK R1/4 for robustness
    if (waveform == WaveformMode::MC_DPSK) {
        mod = Modulation::DQPSK;
        rate = CodeRate::R1_4;
        apply_environment_force();
        return;
    }

    // OFDM_NARROW: the measured narrowband ladder (kNarrowCoherentLadder).
    if (waveform == WaveformMode::OFDM_NARROW) {
        const CoherentPick pick = selectNarrowCoherentOFDM(snr_db, fading_index);
        mod = pick.mod;
        rate = pick.rate;
        apply_environment_force();
        return;
    }

    // OFDM band is COHERENT-ONLY (Poor routes to MC-DPSK upstream via
    // kOFDMEntryFloorPoorDb, so OFDM never reaches this with Poor fading). The single
    // coherent ladder picks BOTH modulation and rate from the measured per-fading-class
    // anchors. See docs/RATE_LADDER_ANCHORS.md.
    const CoherentPick pick = selectCoherentOFDM(snr_db, fading_index);
    mod = pick.mod;
    rate = pick.rate;
    apply_environment_force();
}

// Conservative raw-PHY bitrate estimate per waveform mode. Used by
// TNC STATS and GUI wire-time estimators that need a single bps
// number without knowing the active rate/modulation pair. The numbers
// are the documented "raw PHY (theoretical maximum)" from
// README.md for the production geometry — they are deliberately
// pessimistic vs the per-rate ladder, so use selectOFDMCodeRate()
// when the caller wants per-rate precision.
inline int estimatedBitrateBpsForMode(WaveformMode mode) {
    switch (mode) {
    case WaveformMode::OFDM_NARROW:
        return 386;   // DQPSK R1/2, 18 data carriers @ 21.429 sym/s
    case WaveformMode::MC_DPSK:
        return 375;   // 8 carriers DQPSK R1/4 @ 93.75 sym/s
    case WaveformMode::OFDM_CHIRP:
        return 2208;  // DQPSK R1/2, 53 data carriers @ 41.667 sym/s
    case WaveformMode::OTFS_EQ:
    case WaveformMode::OTFS_RAW:
    case WaveformMode::MFSK:
    case WaveformMode::AUTO:
        return 0;
    }
    return 0;
}

} // namespace protocol
} // namespace ultra
