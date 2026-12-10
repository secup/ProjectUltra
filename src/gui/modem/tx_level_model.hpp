#pragma once

// TxLevelModel: where this station's OFDM data sits on the air relative to the MC-DPSK handshake
// its peer reads the connect SNR on (INV-SNR-PAPR-001). The connect pick and the waveform follow
// judge OFDM candidacy at reading - offsetDb() (connection_policy::selectLadderRungPaprCorrected).
//
// Computed, not measured from audio. On a peak-limited transmitter the gap has two parts, both known:
//  - the waveforms' crests under one peak: ultra::tx_level::ofdmBelowHandshakeDb, the encoder's own
//    output pinned by CTest TxLevelModel, at the rung OFDM candidacy is judged on (the wideband
//    ladder's lowest);
//  - the drives the front end scaled them to: its software ALC drives connected OFDM data harder
//    than the handshake (the GUI's alc_tx_drive_), so OFDM rides 20 log10(ofdm peak / handshake
//    peak) higher. The front end reports each transmission's peak (StationCore::noteTransmitted).
// An average-normalized transmitter (the simulator's `--tx-model sim`) puts every burst at one
// average level: no gap.
//
// Until 2026-12-10 the GUI alone learned the offset from its bursts' audio (an exponential average
// of the levels it had sent): it mixed every rung a session ran (-3.1 dB at QPSK R1/4, +1.0 dB at
// 64QAM R3/4), counted a 16-FSK CONNECT retry (constant envelope, ~6 dB above DBPSK) as handshake,
// and the TNC kept the -2.9 dB prior for the life of the process.
//
// Thread-safe: transmissions are noted from the front end's TX path (its main loop, or a protocol
// callback on the decode thread); a leaf lock.

#include "protocol/waveform_selection.hpp"
#include "ultra/tx_level.hpp"

#include <cmath>
#include <iterator>
#include <mutex>

namespace ultra::gui {

class TxLevelModel {
public:
    // The rung OFDM candidacy is judged on: the wideband ladder's lowest.
    static float floorRungBelowHandshakeDb() {
        const auto& floor = protocol::kWideCoherentLadder[std::size(protocol::kWideCoherentLadder) - 1];
        return tx_level::ofdmBelowHandshakeDb(floor.mod, floor.rate);
    }

    void setPeakLimited(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        peak_limited_ = on;
    }

    // One transmission's peak (the front end's drive for it). A handshake frame sets the handshake
    // drive, a connected OFDM data burst the OFDM drive; anything else is ignored.
    void noteHandshakePeak(float peak) { notePeak(peak, handshake_peak_); }
    void noteOfdmDataPeak(float peak) { notePeak(peak, ofdm_peak_); }

    // Handshake level minus OFDM level (dB); > 0 when OFDM rides lower.
    float offsetDb() const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!peak_limited_) return 0.0f;
        const float crest = floorRungBelowHandshakeDb();
        // Until both drives have been seen, the front end's one drive for both (no ALC move yet).
        const float drive_gap = (handshake_peak_ > 0.0f && ofdm_peak_ > 0.0f)
                                    ? 20.0f * std::log10(ofdm_peak_ / handshake_peak_)
                                    : 0.0f;
        return crest - drive_gap;
    }

private:
    void notePeak(float peak, float& slot) {
        if (!(peak > 0.0f) || !std::isfinite(peak)) return;
        std::lock_guard<std::mutex> lock(mutex_);
        slot = peak;
    }

    mutable std::mutex mutex_;
    bool peak_limited_ = true;
    float handshake_peak_ = 0.0f;
    float ofdm_peak_ = 0.0f;
};

}  // namespace ultra::gui
