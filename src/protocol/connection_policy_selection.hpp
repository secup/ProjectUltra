#pragma once

// connection_policy_selection.hpp - ladder rungs and pick, PAPR correction, mode negotiation.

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

// The wideband OFDM entry floor per channel class (dB, in-band SNR of the OFDM data itself).
inline float ofdmEntryFloorFor(ChannelClassification channel) {
    switch (channel) {
        case ChannelClassification::AWGN: return ofdmEntryFloorAwgnDb();
        case ChannelClassification::GOOD: return ofdmEntryFloorGoodDb();
        case ChannelClassification::MODERATE: return kOFDMEntryFloorModerateDb;
    }
    return 10.0f;
}

// The MC-DPSK sub-ladder: the rung for snr_db among the MC-DPSK rungs alone, laid out below an
// OFDM entry floor of ofdm_floor (+infinity = the rungs on their own floors, for a pick made
// after OFDM was ruled out at an SNR above its floor - selectLadderRungPaprCorrected).
inline LadderRung mcDpskLadderRung(float snr_db, ChannelClassification channel, float ofdm_floor);

inline LadderRung selectLadderRung(float snr_db, ChannelClassification channel) {
    // DIAGNOSTIC force (ULTRA_FORCE_MCDPSK_RUNG=LOW|MID|ROBUST|STANDARD): pin the
    // MC-DPSK rung, bypassing the SNR thresholds, to MEASURE each rung's real floor
    // on the faithful gate. STANDARD is never returned by the selector and ROBUST
    // only in a narrow band, so this is how their floors are measured. No-op unless
    // set; not a production path.
    if (const char* e = std::getenv("ULTRA_FORCE_MCDPSK_RUNG")) {
        const std::string s(e);
        if (s == "LOW")      return ladderRungForId(LadderRungId::ROBUST_LOW);
        if (s == "MID")      return ladderRungForId(LadderRungId::ROBUST_MID);
        if (s == "ROBUST")   return ladderRungForId(LadderRungId::ROBUST);
        if (s == "STANDARD") return ladderRungForId(LadderRungId::STANDARD);
    }
    const float ofdm_floor = ofdmEntryFloorFor(channel);
    if (snr_db >= ofdm_floor) {
        return ladderRungForId(LadderRungId::OFDM_CHIRP);
    }
    return mcDpskLadderRung(snr_db, channel, ofdm_floor);
}

inline LadderRung mcDpskLadderRung(float snr_db, ChannelClassification channel, float ofdm_floor) {
    float robust_mid_floor = 5.0f;  // ROBUST_MID floor below DQPSK (the robust MC-DPSK fallback)

    // OFDM entry floors are the SINGLE source in waveform_selection.hpp
    // (kOFDMEntryFloor*Db) so this enum-keyed path and the fading-index-keyed
    // recommendWaveformAndRate() can't drift. robust_mid_floor is the MC-DPSK
    // ROBUST_MID floor, local to this ladder.
    switch (channel) {
        case ChannelClassification::AWGN:
            robust_mid_floor = 5.0f;
            break;
        case ChannelClassification::GOOD:
            robust_mid_floor = 6.0f;
            break;
        case ChannelClassification::MODERATE:
            robust_mid_floor = 7.0f;
            break;
    }

    // The DQPSK rung (ROBUST = DQPSK/1024/R1/4, ~2x DBPSK throughput) occupies the top of
    // the MC-DPSK sub-band, [robust_dqpsk_floor, ofdm_floor), partitioned by per-rung
    // GEOMETRY: DQPSK R1/4 needs ~+2.5 dB over DBPSK (the differential BPSK->QPSK gap).
    // MEASURED on BENIGN channels: forced DQPSK decodes CRC-clean at good@8/10/12,
    // matching the +2.3 dB prediction.
    //
    // FAST-FADING (Moderate/Poor): the DIFFERENTIAL demod compounds the Doppler phase
    // error symbol-to-symbol, so DQPSK costs MORE than +2.5 dB there and its floor is
    // UNMEASURED. DQPSK stays unreachable on fading channels until a fading floor-probe
    // sets a principled threshold. Control stays fixed DBPSK/1024, so this is a pure
    // selector decision.
    float robust_dqpsk_floor = ofdm_floor;  // every class sets it below
    switch (channel) {
        case ChannelClassification::AWGN:
        case ChannelClassification::GOOD:
            // On the rig (MPG@9, round-trip-safe window=3) DQPSK matches DBPSK reliability
            // at ~2x goodput across effective connect-SNR ~2.4-9 dB. The +2.5 dB
            // differential BPSK->QPSK geometry margin is an AWGN bound and
            // over-penalizes DQPSK on FADING, where ARQ means only the good-fade frames
            // must decode. Use a validated-conservative +1.0 dB over the ROBUST_MID floor,
            // clamped below the OFDM floor, keeping a thin buffer above the deep-fade
            // fallback.
            //
            // Never below the ROBUST_MID floor it is a margin over: when the OFDM entry floor
            // sits under it (the measured Good floor, ofdmEntryFloorGoodDb) the sub-band is ROBUST_MID / ROBUST_LOW
            // up to the OFDM floor.
            robust_dqpsk_floor = std::max(
                robust_mid_floor, std::min(robust_mid_floor + 1.0f, ofdm_floor - 0.5f));
            break;
        case ChannelClassification::MODERATE:
            robust_dqpsk_floor = 15.0f;  // > ofdm 14 -> no DQPSK; fading DQPSK floor
                                         // unmeasured.
            break;
    }

    if (snr_db >= robust_dqpsk_floor) {
        return ladderRungForId(LadderRungId::ROBUST);  // DQPSK R1/4 — ~2x DBPSK
    }
    // 16-FSK R1/4 (ROBUST_LOW) below the channel SNR where 16-FSK-F (ROBUST_MID: twice the rate,
    // the same PHY) stops paying - the break-even of a rate twice as high - on the scale the pick
    // reads: the DBPSK CONNECT's reading, kMcDpskReadingBelowChannelDb under the channel on the
    // production TX path (16-FSK readings are reported DBPSK-equivalent). Crossovers
    // (kMcDpskRungModulations' table, 20 trials): AWGN 16-FSK 8/20 at -12 dB where 16-FSK-F is
    // 0/20, both 20/20 at -10 -> ~-11; ITU Good 16-FSK-F carries more at -10 (6 vs 10 of 20 at half
    // the rate) and the same at -12 (1 vs 2) -> ~-12. Moderate and Poor are unmeasured and use the
    // Good value. The receiver's rate commands move the session from there in either direction.
    // ("Dbpsk" in the names: the middle rung runs at DBPSK's rate.)
    constexpr float kDbpskCrossoverAwgnDb = -11.0f;   // channel SNR, measured (above)
    constexpr float kDbpskCrossoverFadingDb = -12.0f;
    const float mfsk_below_db =
        ((channel == ChannelClassification::AWGN) ? kDbpskCrossoverAwgnDb : kDbpskCrossoverFadingDb) -
        kMcDpskReadingBelowChannelDb;
    if (snr_db < mfsk_below_db) {
        return ladderRungForId(LadderRungId::ROBUST_LOW);  // 16-FSK R1/4 (deepest fallback)
    }
    return ladderRungForId(LadderRungId::ROBUST_MID);  // 16-FSK-F R1/4
}

inline LadderRung selectLadderRung(float snr_db, float fading_index) {
    return selectLadderRung(snr_db, classifyChannel(fading_index));
}

// THE LADDER RUNG ON THE CHANNEL SNR (INV-SNR-SCALE-001): the connect pick and the waveform follow on
// one scale, every threshold a crossover measured on the dial. OFDM at or above the class's floor
// (ofdmChannelFloorDb); below it the MC-DPSK rung: 16-FSK under the 16-FSK / 16-FSK-F crossover
// (AWGN -11, fading -12 dB, kMcDpskRungModulations' table: AWGN 16-FSK 8/20 at -12 dB where 16-FSK-F
// is 0/20, both 20/20 at -10; ITU Good 16-FSK-F carries more at -10 and the same at -12), 16-FSK-F
// above it. DQPSK is never a connect pick: below the OFDM floor it does not pay (its thresholds,
// mcDpskLadderRung, sit above the dial OFDM floors); in a session the receiver commands it on its
// own evidence. Moderate and Poor use the fading value. ULTRA_FORCE_MCDPSK_RUNG pins an MC-DPSK rung
// (diagnostic), as for selectLadderRung.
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

// PEAK-LIMITED TRANSMITTER: PAPR CORRECTION OF THE CONNECT-TIME PICK (ULTRA_PAPR_SNR_CORRECTION,
// default on). The connect SNR is measured on the peer's MC-DPSK handshake frames. A transmitter
// that scales every burst to the same PEAK (the hardware TX path, normalizeTxBurstForHardware; a
// real PA is peak-limited too) sends OFDM data at a different average in-band power than the
// MC-DPSK frames the SNR was read on, because the two waveforms' peak-to-average ratios differ
// (INV-SNR-PAPR-001). The OFDM floors and anchors are in OFDM's own SNR, so OFDM candidacy and its
// entry rate are judged at snr_db - ofdm_offset_db; the MC-DPSK rungs keep the measured SNR, which
// was measured on MC-DPSK. ofdm_offset_db is 0 when the transmitter normalizes average power
// (`--tx-model sim`), so the pick is unchanged there.
inline bool paprSnrCorrectionEnabled() {
    static const bool on = [] {
        const char* e = std::getenv("ULTRA_PAPR_SNR_CORRECTION");
        return !(e != nullptr && e[0] == '0' && e[1] == '\0');
    }();
    return on;
}

// The offset comes from the station's TX level model (gui/modem/tx_level_model.hpp): the encoder's
// crest gap at the lowest wideband rung (ultra/tx_level.hpp, pinned by CTest TxLevelModel) minus
// the front end's drive gap. The -2.9 dB constant that stood here until 2026-12-10 was measured on
// QPSK sessions (GUI gate, `TX level` log: CONNECT -16.3 dB, OFDM data -13.3..-13.8 dB).

inline LadderRung selectLadderRungPaprCorrected(float snr_db, float fading_index,
                                                float ofdm_offset_db,
                                                float ofdm_floor_shift_db = 0.0f) {
    const ChannelClassification channel = classifyChannel(fading_index);
    const LadderRung measured = selectLadderRung(snr_db, channel);
    if ((ofdm_offset_db == 0.0f || !std::isfinite(ofdm_offset_db)) && ofdm_floor_shift_db == 0.0f) {
        return measured;
    }
    // OFDM judged at the SNR its own payload will see: below the reading when it rides lower
    // (offset > 0), above when it rides higher (offset < 0, peak-controlled OFDM over the
    // 8-carrier DPSK payload the reading measured). A floor shift raises the OFDM floor for this
    // decision only (the waveform follow's own floors, ofdmFollowFloorShiftDb).
    const float offset = std::isfinite(ofdm_offset_db) ? ofdm_offset_db : 0.0f;
    const LadderRung corrected =
        selectLadderRung(snr_db - offset - ofdm_floor_shift_db, channel);
    if (isOFDMMode(corrected.waveform)) return corrected;
    if (!isOFDMMode(measured.waveform)) return measured;
    // OFDM would land below its floor: the best MC-DPSK rung at the MEASURED SNR, on the MC-DPSK
    // rungs' own floors. (Capping the SNR just under the OFDM floor would throw the reading away
    // whenever that floor sits below the MC-DPSK floors.)
    return mcDpskLadderRung(snr_db, channel, std::numeric_limits<float>::infinity());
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
