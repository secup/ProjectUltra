#pragma once

// Connected group-start acquisition (docs/EVM_RATE_SELECTION_2026_11_08.md speed stack;
// docs/INVARIANTS.md INV-SYNC-STRUCT-001..005).
//
// A connected receiver finds every OFDM group start by its frame STRUCTURE (the preamble-less chi
// detector, IWaveform::detectFrameStructure, dispatched from StreamingDecoder::searchForSync), and
// a sender omits the 1.2 s chirp from its warm burst descriptors. The chirp stays at connect, on an
// RTO resend, on the descriptor after any unclean group, and on a 500 Hz switch to a low rung
// (Connection::rateSwitchCarriesAnchor). The per-group chirp mode (ULTRA_BURST_ACQ=chirp) and its
// anchor-skip schedule (ULTRA_ANCHOR_SKIP_K, the NEXT_LIGHT announcement) were deleted 2026-12-04
// (R15, operator decision to drop the rig-A/B baselines).
//
// The one exception is a receiver that joins WITHOUT a handshake (`ultra prx`, the GUI's OFDM
// monitor): it has no session CFO reference, and the structure detector's own CFO measurement
// aliases beyond +-fs/(2 x symbol) = +-21.4 Hz while the dual chirp reaches +-50 Hz
// (BUG-STRUCTURE-ACQ-DROPS-CFO), so it waits for group starts that carry a chirp.

#include <atomic>
#include <cstdlib>

namespace ultra {
namespace sync {

namespace detail {
inline std::atomic<bool>& chirpGroupAcquisitionFlag() {
    static std::atomic<bool> flag{false};
    return flag;
}
}  // namespace detail

// A handshake-less receiver calls this once, before any modem object exists.
inline void preferChirpAcquisitionWithoutHandshake() {
    detail::chirpGroupAcquisitionFlag().store(true, std::memory_order_relaxed);
}

// True only in a handshake-less receiver: its connected group-start search waits for a dual chirp.
inline bool chirpGroupAcquisition() {
    return detail::chirpGroupAcquisitionFlag().load(std::memory_order_relaxed);
}

// 500 Hz chirp-less group starts (2026-12-03, ULTRA_NARROW_CHIRPLESS; DEFAULT ON, =0 off). An
// OFDM_NARROW sender also omits the 1.2 s chirp anchor (two 500 ms sweeps)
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
        return e == nullptr || e[0] != '0';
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
