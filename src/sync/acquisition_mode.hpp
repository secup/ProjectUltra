#pragma once

// Connected group-start acquisition (docs/EVM_RATE_SELECTION_2026_11_08.md speed stack;
// docs/INVARIANTS.md INV-SYNC-STRUCT-001..005).
//
// A connected receiver finds every OFDM group start by its frame STRUCTURE (the preamble-less chi
// detector, IWaveform::detectFrameStructure, dispatched from StreamingDecoder::searchForSync), and
// a sender omits the 1.2 s chirp from its warm burst descriptors. The chirp stays at connect, on an
// RTO resend, on the descriptor after any unclean group, and on a 500 Hz switch to a low rung
// (Connection::rateSwitchCarriesAnchor).
//
// The one exception is a receiver that joins WITHOUT a handshake (`ultra prx`, the GUI's OFDM
// monitor): it has no session CFO reference, and the structure detector's own CFO measurement
// aliases beyond +-fs/(2 x symbol) = +-21.4 Hz while the dual chirp reaches +-50 Hz
// (BUG-STRUCTURE-ACQ-DROPS-CFO), so it waits for group starts that carry a chirp.

#include <atomic>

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

// Back to the station's structure acquisition, once no handshake-less receiver runs any more (read
// while decoding: never while one does). `ultra prx` runs the monitor station after its
// handshake-less receivers: the monitor follows sessions as a station does.
inline void restoreStructureAcquisition() {
    detail::chirpGroupAcquisitionFlag().store(false, std::memory_order_relaxed);
}

// True only in a handshake-less receiver: its connected group-start search waits for a dual chirp.
inline bool chirpGroupAcquisition() {
    return detail::chirpGroupAcquisitionFlag().load(std::memory_order_relaxed);
}

// 500 Hz chirp-less group starts. An OFDM_NARROW sender also omits the 1.2 s chirp anchor (two
// 500 ms sweeps) from its warm descriptors, and the receiver finds the group start with the same chi
// structure detector the wideband uses - it builds its templates from the waveform's own geometry (FFT,
// carriers, pilot pattern, and a length spanning that grid's one-codeword control frame: 23 symbols
// on the 2048/21 grid, 9 wideband), so the fewer known cells per symbol are made up in symbols.
// The chirp stays at connect, on resends and after any unclean group (the encoder's reactive gate).
// Against a chirp per group (8 KB, 500 Hz IF filter, 11 cases AWGN 10 - Moderate 20) this carried
// 4570 bps instead of 4020, every case up (+4..+29 %), measured with a 9-symbol template on 21
// carriers (at Good 10 dB ~2 of 9 chirp-less starts were then missed and resent).
//
// 500 Hz descriptor-less steady bursts. A chirp-less 500 Hz burst at the rate, frame size and group size
// its last descriptor declared also omits the 1.07 s descriptor (23 symbols for ~20 changing bits) while
// the PEER reports a steady channel (Connection::peer_reports_steady_, from the reserved drive advisory
// kDriveAdvisorySteadyHold on its ACKs): its first data frame carries the group-start marker (negated
// first LTS symbol), the structure detector has a data-frame template, and every compact frame header
// carries its position and the frame count (INV-OFDM-FRAME-001), which proves the group's N without the
// descriptor (StreamingDecoder::noteBurstMemberPosition). The descriptor stays on resends, switches, lone
// frames and after any unclean group (the chirp gate). Negotiated, not lockstep: only a receiver that
// reports steadiness gets descriptor-less bursts, so a station that never reports it keeps receiving
// descriptors. Gated on the receiver's verdict because a descriptor-less group is lost whole on a
// fading channel far more often than a descriptor'd one (BUG-NARROW-DESCLESS-ACQ-FADING; gating on the
// sender's own clean streak loses 9-49 % on every fading case).

}  // namespace sync
}  // namespace ultra
