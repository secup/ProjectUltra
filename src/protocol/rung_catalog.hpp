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

#include "fec/ldpc_rate_blocks.hpp"
#include "ultra/types.hpp"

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

namespace rung {

// A rung property that has no value (an id off the catalog): the "never decodes" threshold the
// selectors have always used for it.
inline constexpr float kNoRungDb = 99.0f;
// The MI code gap of a rung never measured on its own: the joint fit over every rung (evm_rate_selector.hpp).
inline constexpr double kMiGapJointBits = 0.045;
// The latent controller's logistic slopes (/dB), one per link geometry: the median of the measured
// per-rung fits (latent_rate_controller.hpp). A property of the channel geometry, not of a rung.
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
};

// Canonical order (kOfdm[id - 1]).
inline constexpr OfdmRung kOfdm[] = {
    // id                mod                rate            eta     MI gap  meas.  theta W  theta N  crest
    {kRungIdxQpskR14,  Modulation::QPSK,  CodeRate::R1_4,  3.8f,  0.090, true,   4.9f,  -2.0f, -3.13f},
    {kRungIdxQpskR12,  Modulation::QPSK,  CodeRate::R1_2,  4.7f,  0.050, true,   7.3f,   0.2f, -2.83f},
    {kRungIdxQpskR23,  Modulation::QPSK,  CodeRate::R2_3,  6.05f, 0.040, true,  10.3f,   2.8f, -2.86f},
    {kRungIdxQpskR34,  Modulation::QPSK,  CodeRate::R3_4,  6.65f, 0.035, true,  12.3f,   4.4f, -2.31f},
    {kRungIdxQam8R23,  Modulation::QAM8,  CodeRate::R2_3,  9.1f,  0.055, true,  14.7f,   7.4f, -1.73f},
    {kRungIdxQam8R34,  Modulation::QAM8,  CodeRate::R3_4, 10.0f,  kMiGapJointBits, false, 17.1f, 9.4f, -1.71f},
    {kRungIdxQam16R12, Modulation::QAM16, CodeRate::R1_2, 10.85f, kMiGapJointBits, false, 13.7f, 7.8f, -1.07f},
    {kRungIdxQam16R23, Modulation::QAM16, CodeRate::R2_3, 11.75f, 0.040, true,  17.8f,  11.0f, -1.03f},
    {kRungIdxQam16R34, Modulation::QAM16, CodeRate::R3_4, 12.3f,  0.035, true,  19.5f,  13.0f, -0.96f},
    {kRungIdxQam32R23, Modulation::QAM32, CodeRate::R2_3, 15.5f,  0.050, true,  22.3f,  17.8f, -0.01f},
    {kRungIdxQam64R23, Modulation::QAM64, CodeRate::R2_3, 17.4f,  0.030, true,  24.5f,  19.6f,  0.96f},
    {kRungIdxQam64R34, Modulation::QAM64, CodeRate::R3_4, 17.95f, 0.030, true,  25.7f,  22.0f,  0.93f},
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
