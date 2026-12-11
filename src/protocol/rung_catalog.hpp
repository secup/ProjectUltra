#pragma once

// rung_catalog.hpp - the rung catalog: one record per data rung (INV-RUNG-001, foundation Q6).
//
// A data rung is a (modulation, code rate) a session's DATA frames run on. Each property of a rung
// is held here once, in the rung's record; the functions that used to hold their own per-rung switch
// (evmDecodeThresholdDb, miCodeGapBits, latentThetaForRung, latentNarrowThetaForRung,
// tx_level::ofdmBelowHandshakeDb, coherentRungIndexFor / coherentRungFromIndex, the MC-DPSK rung list
// and its up-step margins) read it. CTest RungCatalog pins the record against frozen copies of
// those switches.
//
// Each column's measurement and model are documented where the model lives:
//   evm_eta_db                   evm_rate_selector.hpp (EVM decode thresholds; it also keys the TX
//                                clip headroom, peak_control::chooseHeadroom)
//   mi_gap_bits                  evm_rate_selector.hpp (INV-RATE-EVM-003)
//   theta_wide_db / _narrow_db   latent_rate_controller.hpp (the measured 50 %-FER tables)
//   tx_crest_below_handshake_db  ultra/tx_level.hpp (INV-SNR-PAPR-001, CTest TxLevelModel)
//   up_margin_db (MC-DPSK)       connection_policy_rungs.hpp (INV-MCDPSK-RATE-001)
//   connect_db / narrow_connect_db  the connect picks' anchors, documented below (CONNECT ANCHORS)
//
// Frame geometry is not a per-rung number but a rule over the modulation and rate, and stays one:
// codewords per frame (connection_policy::recommendCWCount), the pilot grid
// (ofdm_link_adaptation::recommendedPilotSpacing), the ARQ window (connection_policy::ofdmWindowSize).

#include "fec/ldpc_rate_blocks.hpp"
#include "ultra/types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace ultra {
namespace protocol {

// ═══════════ Canonical OFDM rung index ═══════════
// A WIRE-STABLE absolute index for every coherent wideband (mod, rate) rung —
// knob-INDEPENDENT (unlike a ladder-array index, which depends on the ladder's
// order) and NOT LadderRungId (a 3-bit waveform-level id; the whole
// coherent family collapses to one value there). Carried in the tone-burst ACK's
// reinterpreted [rate_hint|rung_cmd] bits (RX authority): the
// RECEIVER measures the channel and commands the sender's next rung outright
// (single decision-maker, sitting where the information is). 0 = no command.
// Values fit 5 bits (1..31). The session rung word continues it with the MC-DPSK rungs, 13..15.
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
    kRungIdxQam32R23 = 10,  // rectangular 4 x 8 32QAM, cw16
    kRungIdxQam64R23 = 11,  // square 64QAM, cw16
    kRungIdxQam64R34 = 12,
    kRungIdxCount = 13,  // first unassigned
};

// A connect anchor that is never cleared: the rung is not picked on that channel class (still forceable
// with ULTRA_FORCE_DATA_MOD/RATE for measurement).
inline constexpr float kRungDisabledDb = 1.0e9f;

namespace rung {

// A rung property that has no value (an id off the catalog): the "never decodes" threshold the
// selectors have always used for it.
inline constexpr float kNoRungDb = 99.0f;
// The MI code gap of a rung never measured on its own: the joint fit over every rung (evm_rate_selector.hpp).
inline constexpr double kMiGapJointBits = 0.045;
// The latent controller's logistic slopes (/dB), one per link geometry: the median of the measured
// per-rung fits (latent_rate_controller.hpp). A property of the channel geometry, not of a rung.
// Held at the 2026-11-08 values with the 2026-12-11 theta re-measure; that sweep's medians are ~0.50
// wide and ~0.41 at 500 Hz, to be A/B'd as their own arm.
inline constexpr float kThetaSlopeWidePerDb = 0.41f;
inline constexpr float kThetaSlopeNarrowPerDb = 0.29f;

struct OfdmRung {
    uint8_t id;                         // canonical index (kRungIdx*), the tone-ACK rung word
    Modulation mod;
    CodeRate rate;
    float evm_eta_db;                   // decision-directed EVM SNR at which the rung's frames decode
    double mi_gap_bits;                 // turbo frame's distance from capacity, bits per coded bit
    bool mi_gap_measured;               // false: the joint fit (kMiGapJointBits)
    float theta_wide_db;                // latent 50 %-FER point, 2.8 kHz (ITU Good)
    float theta_narrow_db;              // latent 50 %-FER point, 500 Hz (ITU Good)
    float tx_crest_below_handshake_db;  // handshake level minus this rung's OFDM level, one peak,
                                        // peak control on
    float connect_db[3];                // wideband connect pick: the in-band SNR from which it is
                                        // picked, per channel class [AWGN, Good, Moderate];
                                        // kRungDisabledDb = never picked there
    float narrow_connect_db;            // 500 Hz connect pick (one column for every class);
                                        // kRungDisabledDb = not on the 500 Hz ladder
};

// ═══════════ CONNECT ANCHORS (connect_db, narrow_connect_db) ═══════════
// The connect pick (selectCoherentOFDM / selectNarrowCoherentOFDM, waveform_selection.hpp) walks the
// rungs fastest first and takes the first whose anchor the (SNR, channel class) clears. In a session
// the receiver chooses the rung; there the anchors only say which rungs may be commanded
// (commandable(): any wideband anchor below kRungDisabledDb). Anchors come from MEASUREMENT, not
// hand-tuning (docs/RATE_LADDER_ANCHORS.md).
//
// WIDEBAND, by rung:
// - QPSK R1/4, the FLOOR rung: selectCoherentOFDM returns it below every anchor, so its anchors only
//   mark it enabled; the OFDM-vs-MC-DPSK boundary is the entry floor (ofdmEntryFloorAwgnDb /
//   ofdmEntryFloorGoodDb / kOFDMEntryFloorModerateDb, which its Moderate anchor equals). AWGN/Good
//   8 dB: the measure_ack_fer floor sweep (2 seeds x 150) puts QPSK R1/4 at 17 % FER on ITU Good
//   8 dB, 29/35 % at 6 dB. QAM8/8PSK R1/4 measures DOMINATED by QPSK R1/2 (equal FER, -33 %
//   capacity) - do not add low-rate dense rungs.
// - QPSK R1/2: AWGN/Good 10: Good@10 measured + AWGN<=Good monotonicity; MOD 18 unmeasured, likely lower.
// - QPSK R2/3: AWGN@12 measure_ack_fer (floor ~8 dB + ~4 margin); Good@15 measured; MOD@20 measured
//   (moderate R2/3 9/9 PASS @20-24 dB) - a Good/Moderate misclassification costs 1 rung
//   (R3/4->R2/3), not 2.
// - QPSK R3/4: AWGN@15 measure_ack_fer (floor ~12 dB + ~3 margin); Good@20 measured.
// - 8PSK R2/3: GOOD 17.0 (MEASURED): the anchor sits at the THROUGHPUT CROSSOVER, not the FER<=10 %
//   floor - a denser rung carrying more retx still wins while rate x (1-FER) is higher. Swept on ITU
//   Good (= MPG), delivered bps: @16 QPSK R3/4 1686 vs 8PSK R2/3 1499; @18 1914 vs 2106; @20 2066
//   vs 2450; @22 2096 vs 2673; @24 2111 vs 2754. Interpolated crossover 17.0 dB, and 8PSK R2/3 wins
//   at every higher swept point. Only the GOOD column is measured; AWGN 16.0 is a geometry estimate
//   (QPSK R2/3 anchor +3.6 dB). 8PSK: constant envelope (immune to the cheap-card compression that
//   craters 16QAM above drive ~0.70), +3.6 dB over QPSK (16QAM ~+7).
// - 8PSK R3/4: KEEP DISABLED - DOMINATED: on the turbo PHY it decodes on fading (ITU Good 24/13/7/2 %
//   FER at 16/18/20/22 dB, Moderate 25 % at 20) but 16QAM R2/3 delivers more at every swept SNR on
//   both (Good 20 dB: 2.45 vs 2.09 bits per carrier). An AWGN-only anchor would also expose it to the
//   classifier hazard (a calm fading stretch classifying AWGN).
//   docs/FADING_ANCHOR_MEASUREMENT_2026_07_26.md. Forceable for measurement.
// - 16QAM R1/2: DISABLED although NOT dominated: ITU Good @20, 4 seeds x 100 frames, 16QAM R1/2
//   passes 87.2 % vs 8PSK R2/3 82.2 % at identical eta=2.0 (R1/2 buys more FEC margin than the denser
//   constellation costs). It stays disabled because the PREDICTIVE CLIMB jumps idx 3 -> 7 purely
//   because 7 > 5 and parks the link there; re-enabling requires fixing the climb (up()/down() below
//   walk the speed order, not the index).
// - 16QAM R2/3: GOOD 26.0: at 20 dB this rung measures 51.4 % FER on ITU Good and never overtakes
//   8PSK R2/3 in 16-24 dB (delivered @20 1890 vs 2450; @24 2700 vs 2754); anchoring it lower selects
//   a rung that fails half its frames (crater/demote churn). 26.0 is EXTRAPOLATED above the highest
//   measured point where 8PSK still wins - re-measure above 24 dB before trusting it. AWGN column
//   DELIBERATELY DISABLED although the rung works on AWGN (forced 16QAM R2/3 on OTASim AWGN passes at
//   dials 12-20 with zero craters, +33.7 % over 8PSK R2/3 at 20 dB): the HAZARD IS THE CLASSIFIER,
//   NOT THE RUNG - a calm fading stretch can classify AWGN (BUG-FADING-INDEX-BLIND) and unlock a rung
//   that fails half its frames on Good. UNLOCK CONDITION: a trustworthy sustained-AWGN
//   classification (or a selector that predicts PER from the measured per-carrier grid). Reproduce:
//   ULTRA_FORCE_DATA_MOD=QAM16 ULTRA_FORCE_DATA_RATE=R2_3 ULTRA_LOCK_RATE=1
//   tools/gui_qso_scenario.sh --channel awgn --snr-db 12 --expect-mod 16QAM --expect-rate R2/3.
// - 16QAM R3/4 and 32QAM R2/3, measured on the turbo data frame (measure_ack_fer, production
//   geometry, 3 seeds x 40 frames; FER %):
//                   AWGN 50 % point    ITU Good  20 / 22 / 24 / 26 / 28    Moderate 24 / 28 / 32
//     16QAM R2/3        11.7 dB                   8 /  2 /  0 /  0 /  0          14 /  6 /  2
//     16QAM R3/4        13.0                     22 / 12 /  5 /  2 /  1          27 / 15 /  6
//     32QAM R2/3        15.6 (cw16)              36 / 20 / 12 /  2 /  0          38 / 22 / 15
//   Delivered bits per carrier, bits x (1 - FER), on Good: 32QAM R2/3 ties 16QAM R2/3 at 22 dB and
//   leads by 15 % at 24, 21 % at 26, 25 % from 28; 16QAM R3/4 never beats both neighbours there, but
//   is the AWGN rung between ~14 and ~17 dB. On Moderate both lose to 16QAM R2/3 below ~28 dB (5-10 %
//   error floors). GUI gate, forced, AWGN 25 dB, 21 KB: 16QAM R2/3 3600, 16QAM R3/4 4270, 32QAM R2/3
//   (cw8) 4390 bps. The Good anchors matter only for a connect pick without RX authority, and sit
//   above 16QAM R2/3's 26.0 so that pick is unchanged below 27 dB: each rung loses <= 2 % of Good
//   frames there. AWGN and Moderate stay disabled for the classifier hazard above.
// - 64QAM R2/3 and R3/4 (cw16). measure_ack_fer, production geometry, 3 seeds x 20 frames: AWGN 50 %
//   points 16QAM R2/3 9.7, 32QAM R2/3 13.3, 64QAM R2/3 14.6, 64QAM R3/4 15.9 dB (the harness's scale);
//   ITU Good 16QAM R2/3 12.1, 64QAM R2/3 18.8, R3/4 20.0 dB with error floors (pass at 30-32 dB:
//   88 % / 83 %). Delivered bits per carrier on Good at 26 dB: 64QAM R2/3 3.47 vs 32QAM R2/3 3.27;
//   R3/4 pays only above ~30 dB there. Like 32QAM, the rungs exist for the rate controllers; the Good
//   anchors sit above 32QAM's 28 so the connect pick is unchanged below 30 dB.
//
// 500 Hz (narrow_connect_db): ONE fading-safe threshold per rung, for every channel class, because
// (1) a 500 Hz channel fades FLAT (no frequency diversity) and a flat fade is invisible to the
// across-carrier fading index a narrowband handshake measures, so a narrowband session cannot tell
// AWGN, Good and Moderate apart at connect; and (2) the session's rate adaptation is CLIMB-ONLY
// (connection_policy::flatFadingRungCommand: a lower rung only once the incumbent is dead), so a
// connect pick that does not hold loses groups before it is left. Measured with measure_ack_fer
// --waveform narrow --geometry production (turbo data frames, 7.3 Hz, 2 seeds x 20 frames per point)
// with the geometry-normalized TX level (BUG-NARROW-TX-LEVEL, ~9 dB on every rung): AWGN 10 % FER
// points QPSK R1/2 -0.3, R3/4 1.8, 8PSK R2/3 5.8, 16QAM R3/4 8.9, 32QAM R2/3 11.8 dB; ITU Good
// goodput crossovers 8PSK R2/3 5, 16QAM R2/3 8, 32QAM R2/3 14 dB; but ITU Moderate holds 16QAM R2/3
// at >= 30 % FER and 16QAM R3/4 / 32QAM at >= 48 % at any SNR measured (0.5 Hz Doppler against
// 46.7 ms symbols), while 8PSK R2/3 reaches 12 % at 18 dB. Each threshold is where the rung's Moderate
// FER is down to ~10-18 % (QPSK R1/2 5 % at 10 dB, R2/3 18 % at 10 and 7 % at 14, R3/4 12 % at 14,
// 8PSK R2/3 18 % at 14 and 12 % at 18); the 500 Hz ladder stops at 8PSK R2/3, below it falls back to
// QPSK R1/4, and the in-session climb (narrowRungCap) takes AWGN and Good links above it (32QAM R2/3
// holds from ~14 dB on Good).
inline constexpr float kOff = kRungDisabledDb;

// Canonical order (kOfdm[id - 1]).
inline constexpr OfdmRung kOfdm[] = {
    // id               mod                rate            eta     MI gap  meas.  theta W theta N crest
    //   connect: AWGN    Good    Moderate     500 Hz
    {kRungIdxQpskR14,  Modulation::QPSK,  CodeRate::R1_4,  3.8f,  0.090, true,   3.7f,  -4.0f, -3.76f,
     {8.0f,  8.0f,  14.0f}, kOff},
    {kRungIdxQpskR12,  Modulation::QPSK,  CodeRate::R1_2,  4.7f,  0.050, true,   5.5f,  -0.7f, -3.34f,
     {10.0f, 10.0f, 18.0f}, 8.0f},
    {kRungIdxQpskR23,  Modulation::QPSK,  CodeRate::R2_3,  6.05f, 0.040, true,   7.9f,   1.6f, -3.37f,
     {12.0f, 15.0f, 20.0f}, 12.0f},
    {kRungIdxQpskR34,  Modulation::QPSK,  CodeRate::R3_4,  6.65f, 0.035, true,   9.6f,   3.1f, -2.99f,
     {15.0f, 20.0f, kOff}, 15.0f},
    {kRungIdxQam8R23,  Modulation::QAM8,  CodeRate::R2_3,  9.1f,  0.055, true,  11.7f,   5.7f, -2.54f,
     {16.0f, 17.0f, kOff}, 17.0f},
    {kRungIdxQam8R34,  Modulation::QAM8,  CodeRate::R3_4, 10.0f,  kMiGapJointBits, false, 13.4f, 7.1f, -2.54f,
     {kOff, kOff, kOff}, kOff},
    {kRungIdxQam16R12, Modulation::QAM16, CodeRate::R1_2, 10.85f, kMiGapJointBits, false, 10.5f, 5.7f, -1.95f,
     {kOff, kOff, kOff}, kOff},
    {kRungIdxQam16R23, Modulation::QAM16, CodeRate::R2_3, 11.75f, 0.040, true,  13.9f,   8.6f, -1.94f,
     {kOff, 26.0f, kOff}, kOff},
    {kRungIdxQam16R34, Modulation::QAM16, CodeRate::R3_4, 12.3f,  0.035, true,  15.7f,  10.2f, -1.97f,
     {kOff, 27.0f, kOff}, kOff},
    {kRungIdxQam32R23, Modulation::QAM32, CodeRate::R2_3, 15.5f,  0.050, true,  17.7f,  13.3f, -1.25f,
     {kOff, 28.0f, kOff}, kOff},
    {kRungIdxQam64R23, Modulation::QAM64, CodeRate::R2_3, 17.4f,  0.030, true,  19.4f,  15.6f, -0.50f,
     {kOff, 30.0f, kOff}, kOff},
    {kRungIdxQam64R34, Modulation::QAM64, CodeRate::R3_4, 17.95f, 0.030, true,  21.3f,  17.4f, -0.49f,
     {kOff, 32.0f, kOff}, kOff},
};
inline constexpr std::size_t kOfdmCount = sizeof(kOfdm) / sizeof(kOfdm[0]);
static_assert(kOfdmCount == kRungIdxCount - 1, "one record per canonical OFDM rung");

constexpr bool canonicalOrder() {
    for (std::size_t i = 0; i < kOfdmCount; ++i) {
        if (kOfdm[i].id != i + 1) return false;
    }
    return true;
}
static_assert(canonicalOrder(), "kOfdm is indexed by canonical id - 1");

// The record of canonical rung `id`, or nullptr (kRungIdxNone, a word above the OFDM rungs).
constexpr const OfdmRung* ofdm(uint8_t id) {
    return (id >= kRungIdxQpskR14 && id < kRungIdxCount) ? &kOfdm[id - 1] : nullptr;
}
// The canonical id of (mod, rate), or kRungIdxNone when the pair is not an OFDM rung.
constexpr uint8_t ofdmId(Modulation mod, CodeRate rate) {
    for (const auto& r : kOfdm) {
        if (r.mod == mod && r.rate == rate) return r.id;
    }
    return kRungIdxNone;
}
// The code's exact rate, information blocks over the 24 of the base matrix (one table,
// fec/ldpc_rate_blocks.hpp).
constexpr double exactRate(const OfdmRung& r) {
    return ldpc_rate_blocks::rateBlocks(r.rate).info / 24.0;
}

// A rung the receiver may command in a session: the wideband connect pick knows it on some channel
// class. A row disabled on every class is a placeholder, kept forceable for measurement. The 500 Hz
// session commands the same set (under narrowRungCap).
constexpr bool commandable(const OfdmRung& r) {
    for (float db : r.connect_db) {
        if (db < kRungDisabledDb) return true;
    }
    return false;
}
constexpr bool onNarrowLadder(const OfdmRung& r) { return r.narrow_connect_db < kRungDisabledDb; }

// SPEED ORDER: information bits per carrier symbol, bits x exact code rate. A tie goes below to the
// rung with the lower 50 %-FER point (16QAM R1/2 and 8PSK R2/3 both carry 2 bits; 16QAM R1/2 needs
// 13.7 dB on ITU Good, 8PSK R2/3 14.7). The canonical index is NOT this order (16QAM R1/2 is index 7,
// above both 8PSK rungs); anything that steps between rungs walks this one.
constexpr double infoBitsPerSymbol(const OfdmRung& r) {
    return static_cast<double>(getBitsPerSymbol(r.mod)) * exactRate(r);
}
constexpr bool slowerThan(const OfdmRung& a, const OfdmRung& b) {
    const double x = infoBitsPerSymbol(a);
    const double y = infoBitsPerSymbol(b);
    if (x != y) return x < y;
    return a.theta_wide_db < b.theta_wide_db;
}
constexpr std::array<uint8_t, kOfdmCount> sortBySpeed() {
    std::array<uint8_t, kOfdmCount> ids{};
    for (std::size_t i = 0; i < kOfdmCount; ++i) ids[i] = kOfdm[i].id;
    for (std::size_t i = 1; i < kOfdmCount; ++i) {  // insertion sort, slowest first
        for (std::size_t j = i; j > 0 && slowerThan(kOfdm[ids[j] - 1], kOfdm[ids[j - 1] - 1]); --j) {
            const uint8_t t = ids[j];
            ids[j] = ids[j - 1];
            ids[j - 1] = t;
        }
    }
    return ids;
}
// Every OFDM rung's id, slowest first.
inline constexpr std::array<uint8_t, kOfdmCount> kBySpeed = sortBySpeed();

// The rung's position in kBySpeed, or -1 off the catalog.
constexpr int speedRank(uint8_t id) {
    for (std::size_t i = 0; i < kOfdmCount; ++i) {
        if (kBySpeed[i] == id) return static_cast<int>(i);
    }
    return -1;
}
// The next commandable rung faster than `id`, or kRungIdxNone.
constexpr uint8_t up(uint8_t id) {
    const int rank = speedRank(id);
    if (rank < 0) return kRungIdxNone;
    for (std::size_t i = static_cast<std::size_t>(rank) + 1; i < kOfdmCount; ++i) {
        if (commandable(kOfdm[kBySpeed[i] - 1])) return kBySpeed[i];
    }
    return kRungIdxNone;
}
// The next commandable rung slower than `id`, or kRungIdxNone.
constexpr uint8_t down(uint8_t id) {
    for (int i = speedRank(id) - 1; i >= 0; --i) {
        if (commandable(kOfdm[kBySpeed[static_cast<std::size_t>(i)] - 1])) return kBySpeed[static_cast<std::size_t>(i)];
    }
    return kRungIdxNone;
}

// ═══════════ MC-DPSK rungs (session rung words 13..15) ═══════════
// Slowest first; each shares the session's sps, code rate (R1/4) and codewords per frame, so a change
// is a pure constellation change.
inline constexpr uint8_t kMcDpskWordBase = 13;

struct McDpskRung {
    uint8_t word;        // session rung word
    Modulation mod;
    float up_margin_db;  // noise the frame must survive for the next rung up to decode (none at the top)
};

inline constexpr McDpskRung kMcDpsk[] = {
    {kMcDpskWordBase + 0, Modulation::MFSK16, 3.0f},
    {kMcDpskWordBase + 1, Modulation::MFSK16_FAST, 11.0f},
    {kMcDpskWordBase + 2, Modulation::DQPSK, kNoRungDb},
};
inline constexpr int kMcDpskCount = static_cast<int>(sizeof(kMcDpsk) / sizeof(kMcDpsk[0]));
static_assert(kMcDpskWordBase >= kRungIdxCount, "MC-DPSK rung words sit above the OFDM rungs");

// A DPSK constellation step (DBPSK -> DQPSK): the phase decision distance halves, 20 log10(2).
inline constexpr float kDpskConstellationStepDb = 6.02f;

}  // namespace rung
}  // namespace protocol
}  // namespace ultra
