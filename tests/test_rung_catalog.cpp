// test_rung_catalog.cpp - the rung catalog (INV-RUNG-001, rung_catalog.hpp).
//
// 1. Identity: every function that held its own per-rung table before the catalog (2026-12-10)
//    still returns, for every input, what that table returned. The tables are frozen below as they
//    were; a catalog edit that changes a value fails here, so the change is a decision, not a slip.
//    R1b (the connect anchors) adds the two connect ladders, the "enabled" test, the snap helpers and
//    both connect picks over an SNR x fading-index grid.
// 2. The catalog itself: canonical order, (mod, rate) <-> id round trip, the exact code rate, the
//    speed order and the up/down neighbours.

#include "protocol/connection_policy.hpp"
#include "protocol/evm_rate_selector.hpp"
#include "protocol/latent_rate_controller.hpp"
#include "protocol/rung_catalog.hpp"
#include "protocol/waveform_selection.hpp"
#include "ultra/tx_level.hpp"

#include <cmath>
#include <cstdio>
#include <iterator>
#include <limits>

using namespace ultra;
using namespace ultra::protocol;

namespace {

int g_failures = 0;
int g_checks = 0;

void check(bool ok, const char* what, int a = -1, int b = -1) {
    ++g_checks;
    if (!ok) {
        ++g_failures;
        std::printf("FAIL %s (%d, %d)\n", what, a, b);
    }
}
bool same(double x, double y) {
    return (std::isnan(x) && std::isnan(y)) || x == y;
}

// ── The tables as they stood before the catalog (2026-12-10, at ffc62d65), verbatim ──
namespace frozen {

float evmDecodeThresholdDb(uint8_t rung) {
    switch (rung) {
        case 1: return 3.8f;
        case 2: return 4.7f;
        case 3: return 6.05f;
        case 4: return 6.65f;
        case 5: return 9.1f;
        case 6: return 10.0f;
        case 7: return 10.85f;
        case 8: return 11.75f;
        case 9: return 12.3f;
        case 10: return 15.5f;
        case 11: return 17.4f;
        case 12: return 17.95f;
        default: return 99.0f;
    }
}
double miCodeGapBits(uint8_t rung) {
    switch (rung) {
        case 1: return 0.090;
        case 2: return 0.050;
        case 3: return 0.040;
        case 4: return 0.035;
        case 5: return 0.055;
        case 8: return 0.040;
        case 9: return 0.035;
        case 10: return 0.050;
        case 11: return 0.030;
        case 12: return 0.030;
        default: return 0.045;
    }
}
float latentThetaForRung(uint8_t idx) {
    switch (idx) {
        case 1: return 4.9f;
        case 2: return 7.3f;
        case 3: return 10.3f;
        case 4: return 12.3f;
        case 5: return 14.7f;
        case 6: return 17.1f;
        case 7: return 13.7f;
        case 8: return 17.8f;
        case 9: return 19.5f;
        case 10: return 22.3f;
        case 11: return 24.5f;
        case 12: return 25.7f;
        default: return 99.0f;
    }
}
float latentNarrowThetaForRung(uint8_t idx) {
    switch (idx) {
        case 1: return -2.0f;
        case 2: return 0.2f;
        case 3: return 2.8f;
        case 4: return 4.4f;
        case 5: return 7.4f;
        case 6: return 9.4f;
        case 7: return 7.8f;
        case 8: return 11.0f;
        case 9: return 13.0f;
        case 10: return 17.8f;
        case 11: return 19.6f;
        case 12: return 22.0f;
        default: return 99.0f;
    }
}
float ofdmBelowHandshakeDb(Modulation mod, CodeRate rate) {
    struct Row {
        Modulation mod;
        CodeRate rate;
        float db;
    };
    static constexpr Row kRows[] = {
        // Re-measured 2026-12-11 (CTest TxLevelModel) after INV-TX-CLIP-REFERENCE-001 / INV-TX-LTS-REPEAT-001;
        // re-checked 2026-12-12 after INV-TX-LTS-UNCLIPPED-001 (within 0.09 dB).
        {Modulation::QAM64, CodeRate::R3_4, -0.49f}, {Modulation::QAM64, CodeRate::R2_3, -0.50f},
        {Modulation::QAM32, CodeRate::R2_3, -1.25f}, {Modulation::QAM16, CodeRate::R3_4, -1.97f},
        {Modulation::QAM16, CodeRate::R2_3, -1.94f}, {Modulation::QAM8, CodeRate::R3_4, -2.54f},
        {Modulation::QAM8, CodeRate::R2_3, -2.54f},  {Modulation::QAM16, CodeRate::R1_2, -1.95f},
        {Modulation::QPSK, CodeRate::R3_4, -2.99f},  {Modulation::QPSK, CodeRate::R2_3, -3.37f},
        {Modulation::QPSK, CodeRate::R1_2, -3.34f},  {Modulation::QPSK, CodeRate::R1_4, -3.76f},
    };
    for (const auto& r : kRows) {
        if (r.mod == mod && r.rate == rate) return r.db;
    }
    return std::numeric_limits<float>::quiet_NaN();
}
uint8_t coherentRungIndexFor(Modulation mod, CodeRate rate) {
    if (mod == Modulation::QPSK) {
        switch (rate) {
            case CodeRate::R1_4: return 1;
            case CodeRate::R1_2: return 2;
            case CodeRate::R2_3: return 3;
            case CodeRate::R3_4: return 4;
            default: return 0;
        }
    }
    if (mod == Modulation::QAM8) {
        if (rate == CodeRate::R2_3) return 5;
        if (rate == CodeRate::R3_4) return 6;
        return 0;
    }
    if (mod == Modulation::QAM16) {
        if (rate == CodeRate::R1_2) return 7;
        if (rate == CodeRate::R2_3) return 8;
        if (rate == CodeRate::R3_4) return 9;
        return 0;
    }
    if (mod == Modulation::QAM32 && rate == CodeRate::R2_3) return 10;
    if (mod == Modulation::QAM64 && rate == CodeRate::R2_3) return 11;
    if (mod == Modulation::QAM64 && rate == CodeRate::R3_4) return 12;
    return 0;
}
CoherentPick coherentRungFromIndex(uint8_t idx) {
    switch (idx) {
        case 1: return {Modulation::QPSK, CodeRate::R1_4};
        case 2: return {Modulation::QPSK, CodeRate::R1_2};
        case 3: return {Modulation::QPSK, CodeRate::R2_3};
        case 4: return {Modulation::QPSK, CodeRate::R3_4};
        case 5: return {Modulation::QAM8, CodeRate::R2_3};
        case 6: return {Modulation::QAM8, CodeRate::R3_4};
        case 7: return {Modulation::QAM16, CodeRate::R1_2};
        case 8: return {Modulation::QAM16, CodeRate::R2_3};
        case 9: return {Modulation::QAM16, CodeRate::R3_4};
        case 10: return {Modulation::QAM32, CodeRate::R2_3};
        case 11: return {Modulation::QAM64, CodeRate::R2_3};
        case 12: return {Modulation::QAM64, CodeRate::R3_4};
        default: return {Modulation::QPSK, CodeRate::R1_4};
    }
}
constexpr Modulation kMcDpskRungModulations[] = {Modulation::MFSK16, Modulation::MFSK16_FAST,
                                                 Modulation::DQPSK};
float mcDpskUpMarginDbFor(Modulation lower) {
    if (lower == Modulation::MFSK16) return 3.0f;
    if (lower == Modulation::MFSK16_FAST) return 11.0f;
    return 6.02f;
}
constexpr uint8_t kSessionRungWordMcDpskBase = 13;

// The connect ladders and the snap helpers as they stood before R1b (2026-12-10, at c6629afc).
constexpr float kOff = 1.0e9f;
constexpr CoherentRung kNarrowCoherentLadder[] = {
    {Modulation::QAM8,  CodeRate::R2_3, {17.0f, 17.0f, 17.0f}},
    {Modulation::QPSK,  CodeRate::R3_4, {15.0f, 15.0f, 15.0f}},
    {Modulation::QPSK,  CodeRate::R2_3, {12.0f, 12.0f, 12.0f}},
    {Modulation::QPSK,  CodeRate::R1_2, {8.0f, 8.0f, 8.0f}},
};
constexpr CoherentRung kWideCoherentLadder[] = {
    {Modulation::QAM64, CodeRate::R3_4, {kOff, 32.0f, kOff}},
    {Modulation::QAM64, CodeRate::R2_3, {kOff, 30.0f, kOff}},
    {Modulation::QAM32, CodeRate::R2_3, {kOff, 28.0f, kOff}},
    {Modulation::QAM16, CodeRate::R3_4, {kOff, 27.0f, kOff}},
    {Modulation::QAM16, CodeRate::R2_3, {kOff, 26.0f, kOff}},
    {Modulation::QAM8,  CodeRate::R3_4, {kOff, kOff, kOff}},
    {Modulation::QAM8,  CodeRate::R2_3, {16.0f, 17.0f, kOff}},
    {Modulation::QAM16, CodeRate::R1_2, {kOff, kOff, kOff}},
    {Modulation::QPSK,  CodeRate::R3_4, {15.0f, 20.0f, kOff}},
    {Modulation::QPSK,  CodeRate::R2_3, {12.0f, 15.0f, 20.0f}},
    {Modulation::QPSK,  CodeRate::R1_2, {10.0f, 10.0f, 18.0f}},
    {Modulation::QPSK,  CodeRate::R1_4, {8.0f, 8.0f, 14.0f}},
};
bool coherentRungLocallyEnabled(Modulation mod, CodeRate rate) {
    for (const auto& rung : kWideCoherentLadder) {
        if (rung.mod == mod && rung.rate == rate) {
            for (int c = 0; c < 3; ++c) {
                if (rung.min_snr_db[c] < kOff) return true;
            }
            return false;
        }
    }
    return false;
}
uint8_t snapRungIndexDownToEnabled(uint8_t idx) {
    if (idx >= 13) idx = 12;
    for (int i = static_cast<int>(idx); i >= 1; --i) {
        const CoherentPick p = coherentRungFromIndex(static_cast<uint8_t>(i));
        if (coherentRungLocallyEnabled(p.mod, p.rate)) return static_cast<uint8_t>(i);
    }
    return 0;
}
uint8_t snapRungIndexUpToEnabled(uint8_t idx) {
    for (int r = static_cast<int>(idx) + 1; r < 13; ++r) {
        const CoherentPick p = coherentRungFromIndex(static_cast<uint8_t>(r));
        if (coherentRungLocallyEnabled(p.mod, p.rate)) return static_cast<uint8_t>(r);
    }
    return 0;
}
CoherentPick selectNarrowCoherentOFDM(float snr_db) {
    for (const auto& row : kNarrowCoherentLadder) {
        if (snr_db >= row.min_snr_db[0]) return {row.mod, row.rate};
    }
    return {Modulation::QPSK, CodeRate::R1_4};
}
CoherentPick selectCoherentOFDM(float snr_db, float fading_index) {
    const int cls = static_cast<int>(classifyFading(fading_index));
    for (const auto& rung : kWideCoherentLadder) {
        if (snr_db >= rung.min_snr_db[cls]) return {rung.mod, rung.rate};
    }
    return {Modulation::QPSK, CodeRate::R1_4};
}
constexpr float kLatentSlopeWide = 0.41f;
constexpr float kLatentSlopeNarrow = 0.29f;
constexpr double kMiCodeGapJointBits = 0.045;

}  // namespace frozen

constexpr Modulation kAllMods[] = {Modulation::DBPSK, Modulation::BPSK,  Modulation::DQPSK,
                                   Modulation::QPSK,  Modulation::D8PSK, Modulation::QAM8,
                                   Modulation::QAM16, Modulation::QAM32, Modulation::QAM64,
                                   Modulation::QAM256, Modulation::MFSK16, Modulation::MFSK16_FAST,
                                   Modulation::AUTO};
constexpr CodeRate kAllRates[] = {CodeRate::R1_4, CodeRate::R1_3, CodeRate::R1_2, CodeRate::R2_3,
                                  CodeRate::R3_4, CodeRate::R5_6, CodeRate::R7_8, CodeRate::AUTO};

void identity() {
    // Every rung word a byte can carry, the OFDM rungs and everything around them.
    for (int w = 0; w < 256; ++w) {
        const auto id = static_cast<uint8_t>(w);
        check(evmDecodeThresholdDb(id) == frozen::evmDecodeThresholdDb(id), "evmDecodeThresholdDb", w);
        check(miCodeGapBits(id) == frozen::miCodeGapBits(id), "miCodeGapBits", w);
        check(latentThetaForRung(id) == frozen::latentThetaForRung(id), "latentThetaForRung", w);
        check(latentNarrowThetaForRung(id) == frozen::latentNarrowThetaForRung(id),
              "latentNarrowThetaForRung", w);
        check(latentThetaForRung(id, LatentLinkGeometry::Wideband) == frozen::latentThetaForRung(id),
              "latentThetaForRung(wide)", w);
        check(latentThetaForRung(id, LatentLinkGeometry::Narrowband) ==
                  frozen::latentNarrowThetaForRung(id),
              "latentThetaForRung(narrow)", w);
        const CoherentPick now = coherentRungFromIndex(id);
        const CoherentPick then = frozen::coherentRungFromIndex(id);
        check(now.mod == then.mod && now.rate == then.rate, "coherentRungFromIndex", w);
    }
    for (Modulation m : kAllMods) {
        for (CodeRate r : kAllRates) {
            check(coherentRungIndexFor(m, r) == frozen::coherentRungIndexFor(m, r),
                  "coherentRungIndexFor", static_cast<int>(m), static_cast<int>(r));
            if (peak_control::enabled()) {
                check(same(tx_level::ofdmBelowHandshakeDb(m, r), frozen::ofdmBelowHandshakeDb(m, r)),
                      "ofdmBelowHandshakeDb", static_cast<int>(m), static_cast<int>(r));
            }
        }
        check(connection_policy::mcDpskUpMarginDbFor(m) == frozen::mcDpskUpMarginDbFor(m),
              "mcDpskUpMarginDbFor", static_cast<int>(m));
    }
    check(connection_policy::kMcDpskRungCount == 3, "kMcDpskRungCount");
    for (int i = 0; i < connection_policy::kMcDpskRungCount; ++i) {
        check(connection_policy::kMcDpskRungModulations[i] == frozen::kMcDpskRungModulations[i],
              "kMcDpskRungModulations", i);
    }
    check(connection_policy::kSessionRungWordMcDpskBase == frozen::kSessionRungWordMcDpskBase,
          "kSessionRungWordMcDpskBase");
    check(latentSlopePerDb(LatentLinkGeometry::Wideband) == frozen::kLatentSlopeWide, "slope wide");
    check(latentSlopePerDb(LatentLinkGeometry::Narrowband) == frozen::kLatentSlopeNarrow, "slope narrow");
    check(kMiCodeGapJointBits == frozen::kMiCodeGapJointBits, "MI joint gap");
}

bool sameRow(const CoherentRung& a, const CoherentRung& b) {
    return a.mod == b.mod && a.rate == b.rate && a.min_snr_db[0] == b.min_snr_db[0] &&
           a.min_snr_db[1] == b.min_snr_db[1] && a.min_snr_db[2] == b.min_snr_db[2];
}

void ladders() {
    check(std::size(kWideCoherentLadder) == std::size(frozen::kWideCoherentLadder), "wide ladder size");
    for (std::size_t i = 0; i < std::size(frozen::kWideCoherentLadder); ++i) {
        check(sameRow(kWideCoherentLadder[i], frozen::kWideCoherentLadder[i]), "wide ladder row",
              static_cast<int>(i));
    }
    check(std::size(kNarrowCoherentLadder) == std::size(frozen::kNarrowCoherentLadder),
          "narrow ladder size");
    for (std::size_t i = 0; i < std::size(frozen::kNarrowCoherentLadder); ++i) {
        check(sameRow(kNarrowCoherentLadder[i], frozen::kNarrowCoherentLadder[i]), "narrow ladder row",
              static_cast<int>(i));
    }
    for (Modulation m : kAllMods) {
        for (CodeRate r : kAllRates) {
            check(coherentRungLocallyEnabled(m, r) == frozen::coherentRungLocallyEnabled(m, r),
                  "coherentRungLocallyEnabled", static_cast<int>(m), static_cast<int>(r));
        }
    }
    for (int w = 0; w < 256; ++w) {
        const auto id = static_cast<uint8_t>(w);
        check(snapRungIndexDownToEnabled(id) == frozen::snapRungIndexDownToEnabled(id), "snapDown", w);
        check(snapRungIndexUpToEnabled(id) == frozen::snapRungIndexUpToEnabled(id), "snapUp", w);
    }
    // The connect picks over SNR x every channel class's fading index.
    constexpr float kFading[] = {0.0f, 0.2f, 0.35f, 0.5f, 0.65f, 0.8f, 1.0f, 1.5f};
    for (int t = -80; t <= 160; ++t) {
        const float snr = 0.25f * static_cast<float>(t);
        const CoherentPick n = selectNarrowCoherentOFDM(snr, 0.0f);
        const CoherentPick nf = frozen::selectNarrowCoherentOFDM(snr);
        check(n.mod == nf.mod && n.rate == nf.rate, "selectNarrowCoherentOFDM", t);
        for (float f : kFading) {
            const CoherentPick w = selectCoherentOFDM(snr, f);
            const CoherentPick wf = frozen::selectCoherentOFDM(snr, f);
            check(w.mod == wf.mod && w.rate == wf.rate, "selectCoherentOFDM", t,
                  static_cast<int>(f * 100));
        }
    }
}

// Speed order and the up/down neighbours.
void speed() {
    // The ladder was hand-ordered fastest first; the speed order reproduces it.
    for (std::size_t i = 0; i < rung::kOfdmCount; ++i) {
        const auto& row = frozen::kWideCoherentLadder[rung::kOfdmCount - 1 - i];
        check(rung::kBySpeed[i] == rung::ofdmId(row.mod, row.rate), "speed order", static_cast<int>(i));
    }
    // With today's catalog (the rungs out of index order, 8PSK R3/4 and 16QAM R1/2, are not
    // commandable) a step in the speed order lands where the index snap did.
    for (const auto& r : rung::kOfdm) {
        if (!rung::commandable(r)) continue;
        check(rung::up(r.id) == snapRungIndexUpToEnabled(r.id), "up == snap up", r.id);
        check(rung::down(r.id) == snapRungIndexDownToEnabled(static_cast<uint8_t>(r.id - 1)),
              "down == snap down", r.id);
    }
    check(rung::down(kRungIdxQpskR14) == kRungIdxNone && rung::up(kRungIdxQam64R34) == kRungIdxNone,
          "ends");
    check(rung::up(kRungIdxNone) == kRungIdxNone && rung::down(kRungIdxCount) == kRungIdxNone,
          "off catalog");
    // The case the index cannot express: from 16QAM R1/2 (index 7, two bits per symbol like 8PSK
    // R2/3 but the lower 50 % point) up is 8PSK R2/3, not 16QAM R2/3.
    check(rung::up(kRungIdxQam16R12) == kRungIdxQam8R23, "16QAM R1/2 up", rung::up(kRungIdxQam16R12));
    check(rung::down(kRungIdxQam16R12) == kRungIdxQpskR34, "16QAM R1/2 down",
          rung::down(kRungIdxQam16R12));
}

void catalog() {
    for (const auto& r : rung::kOfdm) {
        check(rung::ofdm(r.id) == &r, "ofdm(id) is the record", r.id);
        check(rung::ofdmId(r.mod, r.rate) == r.id, "ofdmId round trip", r.id);
        check(rung::exactRate(r) == exactCodeRate(r.rate), "exactRate", r.id);
        check(r.mi_gap_measured || r.mi_gap_bits == rung::kMiGapJointBits, "unmeasured gap = joint fit",
              r.id);
    }
    check(rung::ofdm(kRungIdxNone) == nullptr && rung::ofdm(kRungIdxCount) == nullptr, "ofdm off range");
    for (int i = 0; i < rung::kMcDpskCount; ++i) {
        check(rung::kMcDpsk[i].word == rung::kMcDpskWordBase + i, "MC-DPSK word", i);
        check(connection_policy::decodeMcDpskRungCommand(rung::kMcDpsk[i].word) == i, "MC-DPSK decode", i);
        check(connection_policy::encodeMcDpskRungCommand(i) == rung::kMcDpsk[i].word, "MC-DPSK encode", i);
    }
}

}  // namespace

int main() {
    identity();
    ladders();
    speed();
    catalog();
    std::printf("RungCatalog: %d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
