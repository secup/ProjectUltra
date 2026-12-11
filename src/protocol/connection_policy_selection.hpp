#pragma once

// connection_policy_selection.hpp - ladder rungs, the pick on the channel SNR, mode negotiation.

#include "connection_policy_channel.hpp"
#include "connection_policy_connect_snr.hpp"
#include "frame_v2.hpp"
#include "waveform_selection.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/peak_control.hpp"
#include "ultra/types.hpp"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <string>

namespace ultra {
namespace protocol {
namespace connection_policy {

// The modulation a session commits for a waveform: on the OFDM band what the waveform can carry
// (ofdm_link_adaptation::ofdmCarriedModulation: a differential force runs as QPSK there), anywhere
// else the request itself (MC-DPSK's DBPSK/DQPSK/16-FSK are its own). Both stations apply it - the
// responder before its CONNECT_ACK, the initiator to its outbound force when it checks that ACK -
// so a forced profile cannot split the protocol from the PHY (BUG-FORCED-DIFFERENTIAL-OFDM-SPLIT).
inline Modulation committedModulationFor(WaveformMode mode, Modulation mod) {
    return isOFDMMode(mode) ? ofdm_link_adaptation::ofdmCarriedModulation(mod) : mod;
}

inline constexpr uint32_t kScriptedDisconnectLogGraceMs = 2000;

// Hardware scenario lifecycle policy: elapsed time since DISCONNECT TX is not
// completion evidence.  The connection-state callback must first observe the
// terminal transition; only then may the runner apply a short log-flush grace.
inline constexpr bool scriptedDisconnectQuitReady(
    bool completion_observed,
    uint64_t elapsed_since_completion_ms,
    uint32_t grace_ms = kScriptedDisconnectLogGraceMs) {
    return completion_observed && elapsed_since_completion_ms >= grace_ms;
}

struct LadderRung {
    LadderRungId id = LadderRungId::UNKNOWN;
    const char* name = "Unknown";
    WaveformMode waveform = WaveformMode::MC_DPSK;
    Modulation modulation = Modulation::DQPSK;
    CodeRate code_rate = CodeRate::R1_4;
    int num_carriers = 0;
    int samples_per_symbol = 0;
    int cw_count = v2::kDefaultFixedFrameCodewords;
};

inline LadderRung ladderRungForId(LadderRungId id) {
    switch (id) {
        case LadderRungId::ROBUST_LOW:
            // Every MC-DPSK rung runs at ONE baud (sps=1024), the CONTROL waveform's
            // (the handshake profile): a DATA rung at a different baud would re-cut the
            // shared waveform and ship CONNECT_ACK at a baud the peer cannot sync to
            // (handshake strand). Only the constellation and rate vary, handled by the
            // control-profile path like OFDM.
            // The deepest fallback is 16-FSK: ~4 dB below DBPSK at half its rate on a
            // peak-limited TX.
            return {id, "Robust-Low", WaveformMode::MC_DPSK,
                    Modulation::MFSK16, CodeRate::R1_4, 8, 1024, 3};
        case LadderRungId::ROBUST_MID:
            // 16-FSK-F (16-FSK, half-length compact frames: DBPSK's rate at 16-FSK's
            // floor on a peak-limited TX; kMcDpskRungModulations).
            return {id, "Robust-Mid", WaveformMode::MC_DPSK,
                    Modulation::MFSK16_FAST, CodeRate::R1_4, 8, 1024, 3};
        case LadderRungId::ROBUST:
            return {id, "Robust", WaveformMode::MC_DPSK,
                    Modulation::DQPSK, CodeRate::R1_4, 8, 1024,
                    v2::kDefaultFixedFrameCodewords};
        case LadderRungId::STANDARD:
            // sps=1024 like every MC-DPSK rung (see ROBUST_LOW); same
            // constellation/rate as ROBUST (DQPSK 1024 R1/4).
            return {id, "Standard", WaveformMode::MC_DPSK,
                    Modulation::DQPSK, CodeRate::R1_4, 8, 1024,
                    v2::kDefaultFixedFrameCodewords};
        case LadderRungId::OFDM_CHIRP:
            // Coherent-only wideband OFDM. Nominal mod is QPSK; the real data mod
            // comes from recommendDataMode().
            return {id, "OFDM_CHIRP", WaveformMode::OFDM_CHIRP,
                    Modulation::QPSK, CodeRate::R1_4, 0, 0,
                    v2::kDefaultFixedFrameCodewords};
        case LadderRungId::OFDM_NARROW:
            // Coherent (OFDM has no differential path).
            return {id, "OFDM_NARROW", WaveformMode::OFDM_NARROW,
                    Modulation::QPSK, CodeRate::R1_4, 0, 0,
                    v2::kDefaultFixedFrameCodewords};
        case LadderRungId::UNKNOWN:
        default:
            return {};
    }
}

inline LadderRung rungForMCDPSKConfig(Modulation modulation,
                                      int num_carriers,
                                      int samples_per_symbol,
                                      int cw_count) {
    if (num_carriers != 8) {
        return {};
    }
    if (modulation == Modulation::MFSK16 && samples_per_symbol == 1024 && cw_count == 3) {
        return ladderRungForId(LadderRungId::ROBUST_LOW);
    }
    if ((modulation == Modulation::MFSK16_FAST || modulation == Modulation::DBPSK) &&
        samples_per_symbol == 1024 && cw_count == 3) {
        return ladderRungForId(LadderRungId::ROBUST_MID);
    }
    if (modulation == Modulation::DQPSK && samples_per_symbol == 1024 &&
        cw_count == v2::kDefaultFixedFrameCodewords) {
        return ladderRungForId(LadderRungId::ROBUST);
    }
    return {};
}

// THE LADDER RUNG ON THE CHANNEL SNR (INV-SNR-SCALE-001): the connect pick and the waveform follow on
// one scale, every threshold a crossover measured on the dial. OFDM at or above the class's floor
// (ofdmChannelFloorDb); below it the MC-DPSK rung: 16-FSK under the 16-FSK / 16-FSK-F crossover
// (AWGN -11, fading -12 dB, kMcDpskRungModulations' table: AWGN 16-FSK 8/20 at -12 dB where 16-FSK-F
// is 0/20, both 20/20 at -10; ITU Good 16-FSK-F carries more at -10 and the same at -12), 16-FSK-F
// above it. DQPSK is never a connect pick: below the OFDM floor it does not pay (the old reading-scale
// ladder's DQPSK thresholds sat above the dial OFDM floors); in a session the receiver commands it on
// its own evidence. Moderate and Poor use the fading value. ULTRA_FORCE_MCDPSK_RUNG pins an MC-DPSK
// rung (diagnostic: STANDARD is never picked, ROBUST is not a connect pick).
inline constexpr float kMfskCrossoverAwgnDb = -11.0f;
inline constexpr float kMfskCrossoverFadingDb = -12.0f;
inline LadderRung selectLadderRungOnChannel(float channel_db, float fading_index) {
    if (const char* e = std::getenv("ULTRA_FORCE_MCDPSK_RUNG")) {
        const std::string s(e);
        if (s == "LOW")      return ladderRungForId(LadderRungId::ROBUST_LOW);
        if (s == "MID")      return ladderRungForId(LadderRungId::ROBUST_MID);
        if (s == "ROBUST")   return ladderRungForId(LadderRungId::ROBUST);
        if (s == "STANDARD") return ladderRungForId(LadderRungId::STANDARD);
    }
    const FadingClass cls = classifyFading(fading_index);
    if (channel_db >= ofdmChannelFloorDb(static_cast<int>(cls))) {
        return ladderRungForId(LadderRungId::OFDM_CHIRP);
    }
    const float mfsk_below = cls == FadingClass::AWGN ? kMfskCrossoverAwgnDb : kMfskCrossoverFadingDb;
    return ladderRungForId(channel_db < mfsk_below ? LadderRungId::ROBUST_LOW : LadderRungId::ROBUST_MID);
}

inline uint8_t modeToCapabilityBit(WaveformMode mode) {
    switch (mode) {
        case WaveformMode::OFDM_CHIRP:  return ModeCapabilities::OFDM_CHIRP;
        case WaveformMode::OFDM_NARROW: return ModeCapabilities::OFDM_NARROW;
        case WaveformMode::OTFS_EQ:     return ModeCapabilities::OTFS_EQ;
        case WaveformMode::OTFS_RAW:    return ModeCapabilities::OTFS_RAW;
        case WaveformMode::MFSK:        return ModeCapabilities::MFSK;
        case WaveformMode::MC_DPSK:     return ModeCapabilities::MC_DPSK;
        default: return 0;
    }
}

// by_channel: the waveform the link's channel SNR picks (selectLadderRungOnChannel), taken when no
// preference or override names one.
inline WaveformMode selectNegotiatedMode(uint8_t local_caps,
                                         uint8_t remote_caps,
                                         WaveformMode remote_pref,
                                         WaveformMode narrowband_override,
                                         WaveformMode local_pref,
                                         WaveformMode by_channel) {
    const uint8_t common = local_caps & remote_caps;
    if (common == 0) {
        // No overlap in advertised capabilities: fall back to MC-DPSK, the
        // universal robust floor every station implements.
        return WaveformMode::MC_DPSK;
    }

    if (remote_pref != WaveformMode::AUTO &&
        (common & modeToCapabilityBit(remote_pref))) {
        return remote_pref;
    }

    if (narrowband_override != WaveformMode::AUTO &&
        (common & modeToCapabilityBit(narrowband_override))) {
        return narrowband_override;
    }

    if (local_pref != WaveformMode::AUTO &&
        (common & modeToCapabilityBit(local_pref))) {
        return local_pref;
    }

    if (common & modeToCapabilityBit(by_channel)) {
        return by_channel;
    }

    if (common & ModeCapabilities::OFDM_CHIRP) return WaveformMode::OFDM_CHIRP;
    if (common & ModeCapabilities::OFDM_NARROW) return WaveformMode::OFDM_NARROW;
    if (common & ModeCapabilities::MC_DPSK) return WaveformMode::MC_DPSK;

    // Last resort: MC-DPSK, the universal robust floor.
    return WaveformMode::MC_DPSK;
}

}  // namespace connection_policy
}  // namespace protocol
}  // namespace ultra
