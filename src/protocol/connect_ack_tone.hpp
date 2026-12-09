#pragma once
// The CONNECT_ACK as a tone burst (INV-HANDSHAKE-TONE-ACK-001, 2026-12-08).
//
// The responder's answer to a CONNECT is the connect pick and nothing else the initiator needs:
// the data waveform, modulation, code rate, codeword count and ladder rung, whether the profile is
// operator-forced, the PHY mask, and the responder's reading, fading index and transmit release.
// They fit the tone-burst ACK's 32 information bits (tone_burst_payload.hpp), so the answer goes as
// one tone burst - 0.4-0.85 s on the staircase instead of a 3.3-9.5 s MC-DPSK ConnectFrame - and
// the initiator hears it with the tone ACK detector it already runs for data ACKs.
//
// Binding: the burst's CRC is computed in the call's domain (connectAckCrcDomain of the two
// callsign hashes, never the data ACKs' domain 0): it verifies only at the initiator that placed
// this call to this responder, and a data ACK never verifies as a CONNECT_ACK, nor this as a data
// ACK (2^-12 by accident; the field validity in unpackConnectAckWord adds ~1 bit more).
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

#include "protocol/frame_v2.hpp"
#include "waveform/tone_burst_ack/tone_burst_payload.hpp"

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
    return wf | (mod << 2) | (rate << 6) | (cw << 9) | (rung << 13) |
           (static_cast<uint32_t>(a.forced_profile) << 16) |
           (static_cast<uint32_t>(a.phy_mask_v1) << 17) | (snr << 18) | (fading << 23) |
           (release << 26);
}

// nullopt for a word no responder sends: an unused waveform, modulation, rate or rung code.
inline std::optional<ConnectAckTone> unpackConnectAckWord(uint32_t w) {
    ConnectAckTone a;
    const uint32_t wf = w & 0x3;
    if (wf == 3) return std::nullopt;
    a.waveform = wf == 0 ? WaveformMode::MC_DPSK
               : wf == 1 ? WaveformMode::OFDM_CHIRP
                         : WaveformMode::OFDM_NARROW;
    const uint32_t mod = (w >> 2) & 0xF;
    if (mod > static_cast<uint32_t>(Modulation::MFSK16_FAST) || mod == 9) return std::nullopt;
    a.modulation = static_cast<Modulation>(mod);
    const uint32_t rate = (w >> 6) & 0x7;
    if (rate > static_cast<uint32_t>(CodeRate::R7_8)) return std::nullopt;
    a.code_rate = static_cast<CodeRate>(rate);
    a.cw_count = static_cast<int>((w >> 9) & 0xF) + 1;
    const uint32_t rung = (w >> 13) & 0x7;
    if (rung > static_cast<uint32_t>(LadderRungId::OFDM_NARROW)) return std::nullopt;
    a.rung = static_cast<LadderRungId>(rung);
    a.forced_profile = ((w >> 16) & 1u) != 0;
    a.phy_mask_v1 = ((w >> 17) & 1u) != 0;
    a.snr_db = kConnectAckToneSnrFloorDb + kConnectAckToneSnrStepDb * static_cast<float>((w >> 18) & 0x1F);
    const uint32_t fading = (w >> 23) & 0x7;
    a.fading_index = fading == 0 ? -1.0f : kConnectAckToneFadingStep * static_cast<float>(fading - 1);
    a.tx_release_ms = kConnectAckToneReleaseStepMs * ((w >> 26) & 0x3F);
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
// span), and back.
inline waveform::tone_burst_ack::ToneBurstAckPayload connectAckTonePayload(uint32_t w) {
    namespace tba = waveform::tone_burst_ack;
    tba::ToneBurstAckPayload p;
    p.group_seq = static_cast<uint8_t>(w & 0x3F);
    p.frame_mask = static_cast<uint16_t>((w >> 6) & 0xFFFF);
    p.rate_hint = static_cast<uint8_t>((w >> 22) & 0x7);
    p.type = static_cast<tba::AckType>((w >> 25) & 0x1);
    p.drive_advisory = static_cast<uint8_t>((w >> 26) & 0x3);
    p.move_epoch = static_cast<uint8_t>((w >> 28) & 0x3);
    p.rung_cmd = static_cast<uint8_t>((w >> 30) & 0x3);
    return p;
}

inline uint32_t connectAckWordOf(const waveform::tone_burst_ack::ToneBurstAckPayload& p) {
    return (static_cast<uint32_t>(p.group_seq) & 0x3F) |
           ((static_cast<uint32_t>(p.frame_mask) & 0xFFFF) << 6) |
           ((static_cast<uint32_t>(p.rate_hint) & 0x7) << 22) |
           ((static_cast<uint32_t>(p.type) & 0x1) << 25) |
           ((static_cast<uint32_t>(p.drive_advisory) & 0x3) << 26) |
           ((static_cast<uint32_t>(p.move_epoch) & 0x3) << 28) |
           ((static_cast<uint32_t>(p.rung_cmd) & 0x3) << 30);
}

}  // namespace v2
}  // namespace protocol
}  // namespace ultra
