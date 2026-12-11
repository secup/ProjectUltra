#pragma once
// connect_pick - the responder's connect-time choice of waveform and entry rung, as functions of
// their inputs (L7 slice 6, docs/L7_RATE_CONTROL_DESIGN.md §4).
//
// Two stages around the capability negotiation, which stays in Connection (negotiateMode):
//   1. ladderPick: the adaptive ladder's rung for the measured selection SNR, and whether the ladder
//      decides the waveform (a valid reading, no force, no waveform preference, both stations
//      carry the rung's waveform).
//   2. entryRung: for the negotiated waveform, the rung that goes on air first - the
//      recommendation, the bootstrap and entry caps, the forces (the CONNECT's last), the codewords
//      per frame - and the latent controller's seed rung (the automatic pick, before the caps).
//
// Connection gathers the inputs (the pooled readings, the CONNECT's and this station's forces, the
// environment) and commits the result. The functions read no Connection state and no environment
// switch of their own. Two policy helpers they call still read diagnostic switches:
// ULTRA_FORCE_DATA_RATE (capInitialOFDMRate) and ULTRA_FORCE_MCDPSK_RUNG (selectLadderRung).
//
// Pinned by CTest ConnectPickGrid (808 picks through two real engines), identical to the member
// chain it replaced (readConnectEntryInputs / pickConnectEntryRung / commitConnectEntryMode).

#include "protocol/connection_policy.hpp"
#include "protocol/waveform_selection.hpp"
#include "ultra/types.hpp"

#include <cstdint>

namespace ultra {
namespace protocol {
namespace connect_pick {

struct Measurement {
    bool valid = false;               // the connect SNR is a rate-selection reading
    float snr_db = 0.0f;              // the pooled reading (logs, the codeword pick)
    SNRSource source = SNRSource::NONE;
    float entry_fading = 0.0f;        // pooled, shrunk by its cluster count
    float selection_snr_db = 0.0f;    // connectSelectionSnrDb of the reading
    float rate_fading = 0.0f;         // coherence-adjusted
    float papr_offset_db = 0.0f;      // the transmitter's OFDM-vs-handshake level gap
};

struct Forces {
    Modulation connect_mod = Modulation::AUTO;  // the CONNECT's force (wins last)
    CodeRate connect_rate = CodeRate::AUTO;
    int connect_cw = 0;                          // the CONNECT's codewords per frame, 0 = auto
    Modulation env_mod = Modulation::AUTO;       // this station's ULTRA_FORCE_DATA_MOD / _RATE
    CodeRate env_rate = CodeRate::AUTO;
    bool env_rung = false;                       // a valid environment force
    CodeRate operator_max_rate = CodeRate::AUTO; // ULTRA_MAX_OFDM_RATE
    int env_frame_cw = 0;                        // ULTRA_FRAME_CW when in range, else 0
};

struct LadderPick {
    connection_policy::LadderRung rung;
    bool ladder_selected = false;
    float ofdm_selection_snr_db = 0.0f;  // the selection SNR less the PAPR offset
};

// forced_waveform: a waveform preference stands (the peer's, this station's, a narrowband call).
LadderPick ladderPick(const Measurement& m, const Forces& f, bool forced_waveform,
                      uint8_t local_caps, uint8_t remote_caps);

struct Entry {
    WaveformMode waveform = WaveformMode::AUTO;
    Modulation mod = Modulation::AUTO;
    CodeRate rate = CodeRate::AUTO;
    int cw = 0;
    LadderRungId rung_id = LadderRungId::UNKNOWN;
    uint8_t latent_seed = kRungIdxNone;
    bool forced_rung = false;
};

// negotiated: the waveform the ladder or the negotiation chose (AUTO: chosen here from the SNR).
// mc_carriers / mc_sps: this station's MC-DPSK geometry, which names an MC-DPSK rung.
Entry entryRung(const Measurement& m, const Forces& f, const LadderPick& lp, WaveformMode negotiated,
                int mc_carriers, int mc_sps);

}  // namespace connect_pick
}  // namespace protocol
}  // namespace ultra
