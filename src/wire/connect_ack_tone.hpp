#pragma once
// The CONNECT_ACK as a tone burst (INV-HANDSHAKE-TONE-ACK-001, 2026-12-08).
//
// The responder's answer to a CONNECT is the connect pick and nothing else the initiator needs:
// the data waveform, modulation, code rate, codeword count and ladder rung, whether the profile is
// operator-forced, the PHY mask, and the responder's reading, fading index and transmit release.
// They fit the tone-burst ACK's 32 information bits (wire/tone_ack.hpp), so the answer goes as
// one tone burst - 0.4-0.85 s on the staircase instead of a 3.3-9.5 s MC-DPSK ConnectFrame - and
// the initiator hears it with the tone ACK detector it already runs for data ACKs.
//
// Binding: the burst's CRC is computed in the call's domain (connectAckCrcDomain of the two
// callsign hashes, never the data ACKs' domain 0): it verifies only at the initiator that placed
// this call to this responder, and a data ACK never verifies as a CONNECT_ACK, nor this as a data
// ACK (2^-12 by accident). unpackConnectAckWord adds 4.0 bits more: 4144 of the 2^16 profile codes
// name an answer a responder sends (valid codes whose fields agree with the waveform,
// connectAckProfileConsistent; field validity alone passed 43 %, 1.2 bits, until 2026-12-11).
//
// Station identification: the responder's callsign no longer goes out at the connect. It goes out
// in its first IDENT (INV-STATION-ID-001: every kStationIdIntervalMs of a session, and in the
// close) - the operator's decision, 2026-12-08.
//
// Word layout (LSB first):
//   bits  0..1   waveform    0 MC_DPSK, 1 OFDM_CHIRP, 2 OFDM_NARROW (3 invalid)
//   bits  2..5   modulation  Modulation 0..12 (others invalid)
//   bits  6..8   code rate   CodeRate R1_4..R7_8 (7 invalid)
//   bits  9..12  codewords   cw_count - 1 (1..16)
//   bits 13..15  rung        LadderRungId 0..6 (7 invalid)
//   bit  16      forced      CONNECT_FORCED_PROFILE
//   bit  17      PHY mask    PHY_MASK_V1 negotiated
//   bits 18..22  SNR         the responder's reading, kSnrFloorDb + 2 dB x q (q 0..31: -20..+42 dB)
//   bits 23..25  fading      0 = unknown, else (q - 1) x 0.2 (0.0..1.2)
//   bits 26..31  release     the responder's transmit release, 40 ms x q (0..2.52 s), rounded UP
// The two readings are display-only at the initiator (notifyDataModeChanged); the release is
// rounded up so the initiator never keys inside the responder's VOX hang.

#include "ultra/ofdm_link_adaptation.hpp"
#include "wire/tone_ack.hpp"
#include "wire/v2_frame.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

namespace ultra {
namespace protocol {
namespace v2 {

struct ConnectAckTone {
    WaveformMode waveform = WaveformMode::MC_DPSK;
    Modulation modulation = Modulation::DBPSK;
    CodeRate code_rate = CodeRate::R1_4;
    int cw_count = 1;
    LadderRungId rung = LadderRungId::UNKNOWN;
    bool forced_profile = false;
    bool phy_mask_v1 = false;
    float snr_db = 0.0f;
    float fading_index = -1.0f;  // < 0: unknown
    uint32_t tx_release_ms = 0;
};

// The word's bit fields (offset, width), LSB first.
namespace connect_ack_word {
inline constexpr uint32_t kWaveformShift = 0, kWaveformBits = 2;
inline constexpr uint32_t kModulationShift = 2, kModulationBits = 4;
inline constexpr uint32_t kCodeRateShift = 6, kCodeRateBits = 3;
inline constexpr uint32_t kCodewordsShift = 9, kCodewordsBits = 4;
inline constexpr uint32_t kRungShift = 13, kRungBits = 3;
inline constexpr uint32_t kForcedShift = 16;
inline constexpr uint32_t kPhyMaskShift = 17;
inline constexpr uint32_t kSnrShift = 18, kSnrBits = 5;
inline constexpr uint32_t kFadingShift = 23, kFadingBits = 3;
inline constexpr uint32_t kReleaseShift = 26, kReleaseBits = 6;
inline constexpr uint32_t kWordBits = 32;
inline constexpr uint32_t mask(uint32_t bits) { return (1u << bits) - 1u; }
static_assert(kModulationShift == kWaveformShift + kWaveformBits &&
                  kCodeRateShift == kModulationShift + kModulationBits &&
                  kCodewordsShift == kCodeRateShift + kCodeRateBits &&
                  kRungShift == kCodewordsShift + kCodewordsBits &&
                  kForcedShift == kRungShift + kRungBits && kPhyMaskShift == kForcedShift + 1 &&
                  kSnrShift == kPhyMaskShift + 1 && kFadingShift == kSnrShift + kSnrBits &&
                  kReleaseShift == kFadingShift + kFadingBits &&
                  kWordBits == kReleaseShift + kReleaseBits,
              "the CONNECT_ACK word's fields tile its 32 bits");
}  // namespace connect_ack_word

inline constexpr float kConnectAckToneSnrFloorDb = -20.0f;
inline constexpr float kConnectAckToneSnrStepDb = 2.0f;
inline constexpr float kConnectAckToneFadingStep = 0.2f;
inline constexpr uint32_t kConnectAckToneReleaseStepMs = 40;

inline uint32_t packConnectAckWord(const ConnectAckTone& a) {
    uint32_t wf = 3;
    if (a.waveform == WaveformMode::MC_DPSK) wf = 0;
    else if (a.waveform == WaveformMode::OFDM_CHIRP) wf = 1;
    else if (a.waveform == WaveformMode::OFDM_NARROW) wf = 2;
    const uint32_t mod = static_cast<uint32_t>(a.modulation) & 0xF;
    const uint32_t rate = static_cast<uint32_t>(a.code_rate) & 0x7;
    const uint32_t cw = static_cast<uint32_t>(std::clamp(a.cw_count, 1, 16) - 1);
    const uint32_t rung = static_cast<uint32_t>(a.rung) & 0x7;
    const float snr_q = std::round((a.snr_db - kConnectAckToneSnrFloorDb) / kConnectAckToneSnrStepDb);
    const uint32_t snr = static_cast<uint32_t>(std::clamp(std::isfinite(snr_q) ? snr_q : 0.0f, 0.0f, 31.0f));
    uint32_t fading = 0;
    if (a.fading_index >= 0.0f && std::isfinite(a.fading_index)) {
        fading = 1 + static_cast<uint32_t>(std::clamp(
                         std::round(a.fading_index / kConnectAckToneFadingStep), 0.0f, 6.0f));
    }
    const uint32_t release = std::min<uint32_t>(
        63, (a.tx_release_ms + kConnectAckToneReleaseStepMs - 1) / kConnectAckToneReleaseStepMs);
    namespace cw_ = connect_ack_word;
    return (wf << cw_::kWaveformShift) | (mod << cw_::kModulationShift) |
           (rate << cw_::kCodeRateShift) | (cw << cw_::kCodewordsShift) |
           (rung << cw_::kRungShift) |
           (static_cast<uint32_t>(a.forced_profile) << cw_::kForcedShift) |
           (static_cast<uint32_t>(a.phy_mask_v1) << cw_::kPhyMaskShift) |
           (snr << cw_::kSnrShift) | (fading << cw_::kFadingShift) |
           (release << cw_::kReleaseShift);
}

// The profile's fields agree with its waveform: an OFDM answer commits a modulation the OFDM band
// carries (committedModulationFor) on that waveform's own rung, an MC-DPSK answer an MC-DPSK
// constellation on an MC-DPSK rung (or none named). The responder sends the tone only when its word
// unpacks to its own pick (connection_handlers.cpp, `fits`), so a profile outside this - a forced
// one - goes as the ConnectFrame and is never refused; at the initiator these are check bits on top
// of the CRC-12 (BUG-TONE-CONNECT-ACK-COLLISION-FALSE-ACCEPT read OFDM_NARROW DBPSK on a wideband call).
inline bool connectAckProfileConsistent(WaveformMode waveform, Modulation modulation, LadderRungId rung) {
    if (waveform == WaveformMode::MC_DPSK) {
        return isMcDpskModulation(modulation) &&
               (rung == LadderRungId::UNKNOWN || rung == LadderRungId::ROBUST_LOW ||
                rung == LadderRungId::ROBUST_MID || rung == LadderRungId::ROBUST ||
                rung == LadderRungId::STANDARD);
    }
    const LadderRungId own = waveform == WaveformMode::OFDM_CHIRP    ? LadderRungId::OFDM_CHIRP
                           : waveform == WaveformMode::OFDM_NARROW ? LadderRungId::OFDM_NARROW
                                                                   : LadderRungId::UNKNOWN;
    return own != LadderRungId::UNKNOWN && rung == own &&
           ofdm_link_adaptation::isOfdmCarriedModulation(modulation);
}

// nullopt for a word no responder sends: an unused waveform, modulation, rate or rung code, or a
// profile whose fields disagree with its waveform (connectAckProfileConsistent).
inline std::optional<ConnectAckTone> unpackConnectAckWord(uint32_t w) {
    namespace cw_ = connect_ack_word;
    const auto field = [w](uint32_t shift, uint32_t bits) { return (w >> shift) & cw_::mask(bits); };
    ConnectAckTone a;
    const uint32_t wf = field(cw_::kWaveformShift, cw_::kWaveformBits);
    if (wf == 3) return std::nullopt;
    a.waveform = wf == 0 ? WaveformMode::MC_DPSK
               : wf == 1 ? WaveformMode::OFDM_CHIRP
                         : WaveformMode::OFDM_NARROW;
    const uint32_t mod = field(cw_::kModulationShift, cw_::kModulationBits);
    if (mod > static_cast<uint32_t>(Modulation::MFSK16_FAST) || mod == 9) return std::nullopt;
    a.modulation = static_cast<Modulation>(mod);
    const uint32_t rate = field(cw_::kCodeRateShift, cw_::kCodeRateBits);
    if (rate > static_cast<uint32_t>(CodeRate::R7_8)) return std::nullopt;
    a.code_rate = static_cast<CodeRate>(rate);
    a.cw_count = static_cast<int>(field(cw_::kCodewordsShift, cw_::kCodewordsBits)) + 1;
    const uint32_t rung = field(cw_::kRungShift, cw_::kRungBits);
    if (rung > static_cast<uint32_t>(LadderRungId::OFDM_NARROW)) return std::nullopt;
    a.rung = static_cast<LadderRungId>(rung);
    if (!connectAckProfileConsistent(a.waveform, a.modulation, a.rung)) return std::nullopt;
    a.forced_profile = field(cw_::kForcedShift, 1) != 0;
    a.phy_mask_v1 = field(cw_::kPhyMaskShift, 1) != 0;
    a.snr_db = kConnectAckToneSnrFloorDb +
               kConnectAckToneSnrStepDb * static_cast<float>(field(cw_::kSnrShift, cw_::kSnrBits));
    const uint32_t fading = field(cw_::kFadingShift, cw_::kFadingBits);
    a.fading_index = fading == 0 ? -1.0f : kConnectAckToneFadingStep * static_cast<float>(fading - 1);
    a.tx_release_ms =
        kConnectAckToneReleaseStepMs * field(cw_::kReleaseShift, cw_::kReleaseBits);
    return a;
}

// The CONNECT_ACK frame a tone replaces, as the responder would have serialized it (its callsign
// aside: the tone names no one). The initiator enters the session on it (Connection::
// handleConnectAckTone), and a monitor that heard the call follows the session on it.
inline ConnectFrame connectAckFrameOf(const ConnectAckTone& ack, uint32_t responder_hash,
                                      uint32_t initiator_hash) {
    ConnectFrame f;
    f.type = FrameType::CONNECT_ACK;
    f.src_hash = responder_hash;
    f.dst_hash = initiator_hash;
    f.negotiated_mode = static_cast<uint8_t>(ack.waveform);
    f.initial_modulation = static_cast<uint8_t>(ack.modulation);
    f.initial_code_rate = static_cast<uint8_t>(ack.code_rate);
    f.measured_snr = encodeSNR(ack.snr_db);
    f.mode_capabilities = encodeFadingIndex(ack.fading_index);
    f.data_frame_cw_count = static_cast<uint8_t>(ack.cw_count);
    f.ladder_rung_id = ack.rung;
    if (ack.forced_profile) f.flags |= Flags::CONNECT_FORCED_PROFILE;
    if (ack.phy_mask_v1) setPhyMaskV1Capability(f);
    f.tx_release_10ms = static_cast<uint8_t>(std::min<uint32_t>(255, (ack.tx_release_ms + 9) / 10));
    return f;
}

// The call's CRC domain: a 12-bit mix of the initiator's and the responder's 24-bit callsign hashes
// (ordered), never the data ACKs' domain.
inline uint16_t connectAckCrcDomain(uint32_t initiator_hash, uint32_t responder_hash) {
    uint32_t h = (initiator_hash & 0xFFFFFFu) * 0x9E3779B1u;
    h ^= (responder_hash & 0xFFFFFFu) * 0x85EBCA77u;
    h ^= h >> 15;
    h *= 0xC2B2AE3Du;
    h ^= h >> 13;
    uint16_t d = static_cast<uint16_t>((h ^ (h >> 12) ^ (h >> 24)) & 0xFFFu);
    if (d == waveform::tone_burst_ack::kDataAckCrcDomain) d = 0xA5Au;
    return d;
}

// The word in the tone payload's 32 information bits (every field CRC-covered under the production
// span), and back: the word's bits in the order of the payload fields that carry them - group_seq,
// frame_mask, rate_hint, type, drive_advisory, move_epoch, rung_cmd (wire/tone_ack.hpp).
namespace connect_ack_carrier {
namespace tba = waveform::tone_burst_ack;
inline constexpr uint32_t kGroupSeqShift = 0;
inline constexpr uint32_t kFrameMaskShift = kGroupSeqShift + tba::kPayloadGroupSeqBits;     // 6
inline constexpr uint32_t kRateHintShift = kFrameMaskShift + tba::kPayloadFrameMaskBits;    // 22
inline constexpr uint32_t kTypeShift = kRateHintShift + tba::kPayloadRateHintBits;          // 25
inline constexpr uint32_t kAdvisoryShift = kTypeShift + tba::kPayloadTypeBits;              // 26
inline constexpr uint32_t kEpochShift = kAdvisoryShift + tba::kPayloadDriveAdvisoryBits;    // 28
inline constexpr uint32_t kRungCmdShift = kEpochShift + tba::kPayloadMoveEpochBits;         // 30
static_assert(kFrameMaskShift == 6 && kRateHintShift == 22 && kTypeShift == 25 &&
                  kAdvisoryShift == 26 && kEpochShift == 28 && kRungCmdShift == 30,
              "the CONNECT_ACK word's carrier offsets are the wire's");
static_assert(kRungCmdShift + tba::kPayloadRungCmdBits == connect_ack_word::kWordBits,
              "the payload fields other than the CRC carry exactly the 32-bit word");
static_assert(tba::kPayloadBits - tba::kPayloadCRCBits == connect_ack_word::kWordBits,
              "the word is every payload bit the CRC does not take");
}  // namespace connect_ack_carrier

inline waveform::tone_burst_ack::ToneBurstAckPayload connectAckTonePayload(uint32_t w) {
    namespace tba = waveform::tone_burst_ack;
    namespace cc = connect_ack_carrier;
    using connect_ack_word::mask;
    tba::ToneBurstAckPayload p;
    p.group_seq = static_cast<uint8_t>((w >> cc::kGroupSeqShift) & mask(tba::kPayloadGroupSeqBits));
    p.frame_mask = static_cast<uint16_t>((w >> cc::kFrameMaskShift) & mask(tba::kPayloadFrameMaskBits));
    p.rate_hint = static_cast<uint8_t>((w >> cc::kRateHintShift) & mask(tba::kPayloadRateHintBits));
    p.type = static_cast<tba::AckType>((w >> cc::kTypeShift) & mask(tba::kPayloadTypeBits));
    p.drive_advisory =
        static_cast<uint8_t>((w >> cc::kAdvisoryShift) & mask(tba::kPayloadDriveAdvisoryBits));
    p.move_epoch = static_cast<uint8_t>((w >> cc::kEpochShift) & mask(tba::kPayloadMoveEpochBits));
    p.rung_cmd = static_cast<uint8_t>((w >> cc::kRungCmdShift) & mask(tba::kPayloadRungCmdBits));
    return p;
}

inline uint32_t connectAckWordOf(const waveform::tone_burst_ack::ToneBurstAckPayload& p) {
    namespace tba = waveform::tone_burst_ack;
    namespace cc = connect_ack_carrier;
    using connect_ack_word::mask;
    return ((static_cast<uint32_t>(p.group_seq) & mask(tba::kPayloadGroupSeqBits)) << cc::kGroupSeqShift) |
           ((static_cast<uint32_t>(p.frame_mask) & mask(tba::kPayloadFrameMaskBits)) << cc::kFrameMaskShift) |
           ((static_cast<uint32_t>(p.rate_hint) & mask(tba::kPayloadRateHintBits)) << cc::kRateHintShift) |
           ((static_cast<uint32_t>(p.type) & mask(tba::kPayloadTypeBits)) << cc::kTypeShift) |
           ((static_cast<uint32_t>(p.drive_advisory) & mask(tba::kPayloadDriveAdvisoryBits))
            << cc::kAdvisoryShift) |
           ((static_cast<uint32_t>(p.move_epoch) & mask(tba::kPayloadMoveEpochBits)) << cc::kEpochShift) |
           ((static_cast<uint32_t>(p.rung_cmd) & mask(tba::kPayloadRungCmdBits)) << cc::kRungCmdShift);
}

}  // namespace v2
}  // namespace protocol
}  // namespace ultra
