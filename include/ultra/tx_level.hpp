#pragma once

// The transmitted level of each waveform on a peak-limited transmitter.
//
// A radio's transmitter is peak-limited: every burst is scaled to the same peak (the hardware TX
// path, radio::normalizeTxBurstForHardware; a real PA). Each waveform then goes out at its own
// average in-band level under that peak, set by its envelope and by peak control
// (ultra/peak_control.hpp: each OFDM rung is clipped at a headroom derived from its EVM threshold,
// so a dense rung keeps more of its crest and rides lower). The peer reads the connect SNR on the
// DBPSK handshake (CONNECT / CONNECT_ACK), so an OFDM rung's payload sees
//     reading - ofdmBelowHandshakeDb(rung)
// at the same drive.
//
// The table is the encoder's own output, not a fit: a DBPSK CONNECT and a warm burst of each
// wideband rung rendered by ModemEngine, each scaled to one peak, compared on their typical in-band
// level (radio::measureTxBurstInBandRms, the median 50 ms window). CTest TxLevelModel re-measures every
// entry and fails when one moves by more than its tolerance: re-read the table from that test's
// output whenever a burst's content, a rung's headroom or the control frame changes.
//
// History: one constant, -2.9 dB, stood for every rung until 2026-12-10 (GUI-measured on QPSK
// sessions); the GUI then learned an average over whatever rungs it had sent. The rungs span
// -3.8 dB (QPSK R1/4) to -0.5 dB (64QAM R3/4) (2026-12-11; -3.1 to +1.0 before the clip reference
// left out the chirp anchor). Until 2026-12-11 the connect pick judged OFDM at the CONNECT's reading
// minus this gap (the PAPR correction, INV-SNR-PAPR-001, and the reading-to-channel map,
// INV-SNR-READING-001); the pick now reads the channel SNR (INV-SNR-SCALE-001, each span's level in
// phy/core/snr_scale.hpp) and no production path reads this table. It stays the measured record of the
// waveforms' crests (CTest TxLevelModel judges it, SnrTruthOfdm and SnrReadingCalibration print
// and compare against it).

#include "protocol/rung_catalog.hpp"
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
    // CTest TxLevelModel, 2026-12-11 (VE2ABC -> W1AW, three full frames per burst, second burst);
    // held in the rung catalog. Re-measured after the clip stopped counting the chirp anchor in its
    // reference (INV-TX-CLIP-REFERENCE-001: an anchored burst is clipped as hard as a chirpless one,
    // 0.5-1.4 dB more than before) and the LTS pairs left it exact (INV-TX-LTS-REPEAT-001). Re-checked
    // 2026-12-12 with the LTS unclipped at the data's gain (INV-TX-LTS-UNCLIPPED-001): within 0.09 dB.
    if (const auto* r = protocol::rung::ofdm(protocol::rung::ofdmId(mod, rate))) {
        return r->tx_crest_below_handshake_db;
    }
    return std::numeric_limits<float>::quiet_NaN();
}

}  // namespace ultra::tx_level
