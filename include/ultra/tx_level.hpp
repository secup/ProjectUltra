#pragma once

// The transmitted level of each waveform on a peak-limited transmitter (INV-SNR-PAPR-001).
//
// A radio's transmitter is peak-limited: every burst is scaled to the same peak (the hardware TX
// path, sim::normalizeTxBurstForHardware; a real PA). Each waveform then goes out at its own
// average in-band level under that peak, set by its envelope and by peak control
// (ultra/peak_control.hpp: each OFDM rung is clipped at a headroom derived from its EVM threshold,
// so a dense rung keeps more of its crest and rides lower). The peer reads the connect SNR on the
// DBPSK handshake (CONNECT / CONNECT_ACK), so an OFDM rung's payload sees
//     reading - ofdmBelowHandshakeDb(rung)
// at the same drive.
//
// The table is the encoder's own output, not a fit: a DBPSK CONNECT and a warm burst of each
// wideband rung rendered by ModemEngine, each scaled to one peak, compared on their typical in-band
// level (sim::measureTxBurstInBandRms, the median 50 ms window). CTest TxLevelModel re-measures every
// entry and fails when one moves by more than its tolerance: re-read the table from that test's
// output whenever a burst's content, a rung's headroom or the control frame changes.
//
// History: one constant, -2.9 dB, stood for every rung until 2026-12-10 (GUI-measured on QPSK
// sessions); the GUI then learned an average over whatever rungs it had sent. The rungs span
// -3.1 dB (QPSK R1/4) to +1.0 dB (64QAM R3/4).

#include "ultra/peak_control.hpp"
#include "ultra/types.hpp"

#include <cmath>
#include <limits>

namespace ultra::tx_level {

// Handshake level minus OFDM level (dB), both at one peak: > 0 when the OFDM rung rides lower.
// Wideband OFDM rungs with peak control on (the default). NaN for a rung not in the table.
inline float ofdmBelowHandshakeDb(Modulation mod, CodeRate rate) {
    // Without peak control every OFDM burst keeps its full crest: 1.0 dB, measured 0.79-1.23 dB on
    // GUI-gate TX recordings with whitened control frames (2026-11-10). A diagnostic switch
    // (ULTRA_PEAK_CONTROL=0), not re-measured per rung.
    if (!peak_control::enabled()) return 1.0f;
    struct Row {
        Modulation mod;
        CodeRate rate;
        float db;
    };
    // CTest TxLevelModel, 2026-12-10 (VE2ABC -> W1AW, three full frames per burst, second burst).
    static constexpr Row kRows[] = {
        {Modulation::QAM64, CodeRate::R3_4, 0.93f},  {Modulation::QAM64, CodeRate::R2_3, 0.96f},
        {Modulation::QAM32, CodeRate::R2_3, -0.01f}, {Modulation::QAM16, CodeRate::R3_4, -0.96f},
        {Modulation::QAM16, CodeRate::R2_3, -1.03f}, {Modulation::QAM8, CodeRate::R3_4, -1.71f},
        {Modulation::QAM8, CodeRate::R2_3, -1.73f},  {Modulation::QAM16, CodeRate::R1_2, -1.07f},
        {Modulation::QPSK, CodeRate::R3_4, -2.31f},  {Modulation::QPSK, CodeRate::R2_3, -2.86f},
        {Modulation::QPSK, CodeRate::R1_2, -2.83f},  {Modulation::QPSK, CodeRate::R1_4, -3.13f},
    };
    for (const auto& r : kRows) {
        if (r.mod == mod && r.rate == rate) return r.db;
    }
    return std::numeric_limits<float>::quiet_NaN();
}

}  // namespace ultra::tx_level
