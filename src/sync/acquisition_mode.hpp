#pragma once

// Burst acquisition mode (docs/EVM_RATE_SELECTION_2026_11_08.md speed stack).
//
// ULTRA_BURST_ACQ=structure: the connected wideband GROUP-START search runs the
// preamble-less chi structure detector (IWaveform::detectFrameStructure, dispatched from
// StreamingDecoder::searchForSync) instead of the dual-chirp search, and warm burst
// descriptors are sent WITHOUT the 1.2 s chirp (in-group frames are unchanged). LOCKSTEP:
// both stations must run the same mode (no negotiation, by design decision). Read once; the
// encoder, the decoder and the connection all consult this single function so the two halves
// can never disagree in one process. Invariants: docs/INVARIANTS.md INV-SYNC-STRUCT-001..005.

#include <cstdlib>
#include <string>


namespace ultra {
namespace sync {

// Explicit ULTRA_BURST_ACQ wins; unset, structure (the default since 2026-11-09).
inline bool structureAcquisitionEnabled();

// A receiver that joins without a handshake (the GUI's OFDM --monitor mode, `ultra prx`) has no
// session CFO reference. The structure detector then acquires on the CFO it measures from the
// burst itself (BUG-STRUCTURE-ACQ-DROPS-CFO), but that measurement aliases beyond
// +-fs/(2 x symbol) = +-21.4 Hz, while the dual chirp every chirp-preambled frame carries reaches
// +-50 Hz: a receiver whose dial offset is unknown acquires on the chirp. Burst groups sent without
// a chirp are then not acquired; ULTRA_BURST_ACQ=structure decodes them within +-21.4 Hz (an
// explicit value wins). Call before any modem object exists: the mode is read once.
inline void preferChirpAcquisitionWithoutHandshake() {
    if (std::getenv("ULTRA_BURST_ACQ") != nullptr) return;
#ifdef _WIN32
    _putenv_s("ULTRA_BURST_ACQ", "chirp");
#else
    setenv("ULTRA_BURST_ACQ", "chirp", /*overwrite=*/0);
#endif
}

inline bool structureAcquisitionEnabled() {
    static const bool on = [] {
        const char* e = std::getenv("ULTRA_BURST_ACQ");
        if (e != nullptr) return std::string(e) == "structure";
        return true;  // structure acquisition (default since 2026-11-09)
    }();
    return on;
}
// 500 Hz chirp-less group starts (2026-12-03, ULTRA_NARROW_CHIRPLESS; DEFAULT ON, =0 off). Under
// structure acquisition an OFDM_NARROW sender also omits the 1.2 s chirp anchor (two 500 ms sweeps)
// from its warm descriptors, and the receiver finds the group start with the same chi structure
// detector the wideband uses - it builds its templates from the waveform's own geometry (FFT,
// carriers, pilot pattern), so it runs on the 2048/21 grid as is, with fewer known cells per symbol.
// The chirp stays at connect, on resends and after any unclean group (the encoder's reactive gate).
// GUI A/B (8 KB, 500 Hz IF filter, 11 cases AWGN 10 - Moderate 20): 4020 -> 4570 bps, every case up
// (+4..+29 %); at Good 10 dB 2 of 9 chirp-less starts were missed and resent (the structure detector
// has few known cells on 21 carriers), still +13 % there.
// LOCKSTEP: both stations must run the same setting.
inline bool narrowStructureAcquisitionEnabled() {
    static const bool on = [] {
        const char* e = std::getenv("ULTRA_NARROW_CHIRPLESS");
        return structureAcquisitionEnabled() && (e == nullptr || e[0] != '0');
    }();
    return on;
}

// 500 Hz descriptor-less steady bursts (2026-12-03, default on, ULTRA_NARROW_DESC_SKIP=0 off). A chirp-less
// 500 Hz burst at the rate, frame size and group size its last descriptor declared also omits the
// 1.07 s descriptor (23 symbols for ~20 changing bits) while the PEER reports a steady channel
// (Connection::peer_reports_steady_, from the reserved drive advisory kDriveAdvisorySteadyHold on its
// ACKs): its first data frame carries the group-start marker (negated first LTS symbol), the structure
// detector has a data-frame template, and every compact frame header carries its position and the frame
// count (INV-OFDM-FRAME-001), which proves the group's N without the descriptor
// (StreamingDecoder::noteBurstMemberPosition). The descriptor stays on resends, switches, lone frames
// and after any unclean group (the chirp gate). Negotiated, not lockstep: only a receiver that acquires
// chirp-less 500 Hz groups (narrowStructureAcquisitionEnabled) reports steadiness, and a station without
// this code never does, so its peer keeps sending descriptors. Gated on the receiver's verdict because a
// descriptor-less group is lost whole on a fading channel far more often than a descriptor'd one
// (BUG-NARROW-DESCLESS-ACQ-FADING; the sender's own clean streak as the gate lost 9-49 % on every fading
// GUI case).
inline bool narrowDescriptorSkipEnabled() {
    static const bool on = [] {
        const char* e = std::getenv("ULTRA_NARROW_DESC_SKIP");
        return narrowStructureAcquisitionEnabled() && (e == nullptr || e[0] != '0');
    }();
    return on;
}
}  // namespace sync
}  // namespace ultra
