#pragma once

#include "protocol/frame_v2.hpp"
#include "sync/cfo_acquisition.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace ultra {
namespace gui {
namespace streaming_frame_policy {

// The window after a lock's training that the gap reading looks at (lock_gap_spectral reading,
// StreamingDecoder::prepareLockWindow): at least 5000 samples, or three symbols of the profile.
inline constexpr size_t kLockGapCheckSamples = 5000;
// The gap reading (ping_gap_spectral.hpp) calls the training visible when it, its signal power taken
// down by this margin, still clears the window's DPSK test: 3 dB = ~1 dB for the spread of the
// training's own reading + ~2 dB for the fade moving between training and window (~0.1-0.2 s apart;
// 1 Hz Doppler on ITU Poor).
inline constexpr float kGapInformativeMarginDb = 3.0f;
// A chirp signature is real when the sync detector accepted it: both chirps cleared the detector's
// threshold (the larger of its fixed floor and the noise-referenced level, about one false lock per
// hour of noise, BUG-NB-CHIRP-FALSE-LOCK-FILTERED) and the up/down spacing implies a CFO inside the
// acquisition range. No second, fixed correlation floor here: it would refuse chirps the detector
// had proven (a wideband chirp reads ~0.28 at -6 dB and ~0.19 at -10 dB in-band). 0 = no chirp
// detected.
inline constexpr float kChirpCorrFloor = 0.0f;
// A real dual chirp's up/down spacing implies a CFO inside the modem's acquisition range
// (sync/cfo_acquisition.hpp: +/-100 Hz wideband, +/-50 Hz narrowband; the caller passes its chirp's).
// The bound is in HERTZ because the same offset moves the pair by 2·CFO·fs/chirp_rate samples: 10
// samples/Hz on the wideband chirp (2400 Hz in 500 ms) but 96 on the narrowband handshake chirp (500
// Hz in 1 s). A sample bound would be +/-50 Hz on wideband but ~+/-5 Hz on narrowband
// (BUG-NARROW-PING-GAP); a fixed 50 Hz bound on the wideband chirp would leave a link 73 Hz off
// unheard (BUG-CFO-ACQUISITION-50HZ).
inline constexpr float kChirpMaxCfoHz = sync::kCfoAcquisitionRangeHz;
inline bool chirpSignatureReal(float chirp_corr, float chirp_cfo_hz,
                               float acquisition_range_hz = kChirpMaxCfoHz) {
    return chirp_corr > kChirpCorrFloor && std::abs(chirp_cfo_hz) <= acquisition_range_hz;
}
inline constexpr size_t kDefaultFalseLockAdvanceSamples = 1024;
inline constexpr size_t kMinFalseLockAdvanceSamples = 512;
inline constexpr float kMinSyncRecoveryCorrelation = 0.80f;

// Does a window's in-band power read as NOISE against a measured noise reference? Both are
// chi-square power estimates with 2·B·T degrees of freedom (B = the in-band filter's width), so the
// window is noise when it sits within kNoiseSpreads combined spreads of the reference. A signal
// the modem can decode is far outside (0 dB in-band SNR doubles the power). Level-free: only the
// ratio of two powers measured through the same filter on the same receiver enters
// (BUG-RX-ABSOLUTE-LEVEL, INV-RX-LEVEL-001).
inline constexpr double kNoiseSpreads = 3.0;
inline bool inBandPowerReadsAsNoise(double window_power, size_t window_samples,
                                    double noise_power, size_t noise_samples,
                                    double band_hz, double sample_rate_hz) {
    if (!(noise_power > 0.0) || window_samples == 0 || noise_samples == 0) return false;
    const double dof_w = 2.0 * band_hz * static_cast<double>(window_samples) / sample_rate_hz;
    const double dof_n = 2.0 * band_hz * static_cast<double>(noise_samples) / sample_rate_hz;
    const double spread = std::sqrt(2.0 / dof_w + 2.0 / dof_n);
    return window_power <= noise_power * (1.0 + kNoiseSpreads * spread);
}

inline float rms(const float* samples, size_t count) {
    if (!samples || count == 0) {
        return 0.0f;
    }

    float sum = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        sum += samples[i] * samples[i];
    }
    return std::sqrt(sum / static_cast<float>(count));
}

// The spectral reading of the frame after a lock's chirp (ping_gap_spectral::evaluate), with what it
// measured for the log. The connected MC-DPSK decoder's OFDM-anchor test reads it
// (StreamingDecoder::connectedLockIsOfdmAnchor); the noise-verdict fields fed the PING verdict, deleted
// with PING/PONG on 2026-12-10, and are log content only. spectral = measured = the frame's training,
// window and silent spans were all read.
struct LockGapReading {
    bool spectral = false;
    bool training_visible = false;  // the training shows on the DPSK carriers
    bool concentrated = false;      // the window shows a payload's concentration
    bool ofdm_anchor = false;       // the training span starts with an OFDM anchor's LTS pair
    bool measured = false;
    bool gap_is_noise = false;  // no payload concentration, no OFDM anchor, no broadband excess
    // ... at first contact: no DPSK concentration a payload at the frame's own level would show
    // (ping_gap_spectral::Verdict::gap_is_noise_first_contact)
    bool gap_is_noise_first_contact = false;
    bool informative = false;   // a payload at the training's level would have been seen
    float dpsk_x = 0.0f;        // Fisher statistics over the window (chi-square(2K) under noise)
    float mfsk_x = 0.0f;
    float threshold = 0.0f;
    float training_x = 0.0f;    // the training's DPSK statistic at the informative margin
    float level_ratio = 0.0f;   // training span's quietest 5 ms over the louder silent span's median
    float ofdm_z = 0.0f;        // the LTS-pair Rayleigh statistic (Exp(1) under noise)
    int unpassed = 0;           // bins with no noise of their own (outside the receive filter)
    float first_contact_threshold = 0.0f;
    float ofdm_threshold = 0.0f;
    int excised = 0;            // frequencies the silence showed occupied
    int silence_slots = 0;
};

inline size_t falseOFDMLockAdvanceSamples(size_t frame_len, int data_preamble_samples) {
    size_t advance = kDefaultFalseLockAdvanceSamples;
    if (data_preamble_samples > 0) {
        advance = std::max(kMinFalseLockAdvanceSamples,
                           static_cast<size_t>(data_preamble_samples) / 2);
    }
    return std::min(advance, frame_len);
}

inline bool shouldRunControlFirstOFDMPeek(int pending_total_cw,
                                          bool is_ofdm,
                                          bool connected,
                                          size_t frame_len,
                                          size_t control_frame_samples) {
    return pending_total_cw == 0 &&
           is_ofdm &&
           connected &&
           frame_len <= control_frame_samples;
}

inline bool allowSyncRecovery(float sync_correlation) {
    return sync_correlation >= kMinSyncRecoveryCorrelation;
}


// One source of truth for BURST_HEADER payload[4]. In particular, the
// current-group anchor bit must be derived from the same one-shot that chooses
// the physical preamble; otherwise sender and receiver silently disagree at
// the exact timeout-repair boundary where robust acquisition matters most.
inline constexpr uint8_t burstDescriptorFlags(bool carrier_ldpc,
                                               bool current_group_full_anchor) {
    uint8_t flags = 0;
    if (carrier_ldpc) {
        flags |= protocol::v2::ControlFrame::BURST_FLAG_CARRIER_LDPC;
    }
    if (current_group_full_anchor) {
        flags |=
            protocol::v2::ControlFrame::BURST_FLAG_CURRENT_GROUP_FULL_ANCHOR;
    }
    return flags;
}

inline bool isNonDataFrame(bool success, const uint8_t* frame_data, size_t frame_size) {
    if (!success || !frame_data || frame_size < 3) {
        return false;
    }

    const auto type =
        static_cast<protocol::v2::FrameType>(frame_data[protocol::v2::layout::header::kType]);
    return protocol::v2::isControlFrame(type) || protocol::v2::isConnectFrame(type);
}

inline bool shouldStampPhysicalBurstEnd(size_t frame_count,
                                        protocol::WaveformMode mode,
                                        bool supports_data_preamble) {
    // MC-DPSK: every physical DATA turn, singletons included. Its only other burst-end
    // signal is the receiver failing to find a continuation header ~one codeword after the
    // last frame, which arrives AFTER that frame's ACK was requested; without the marker
    // the ACK would be classified asynchronous, held for a whole maximum OFDM turn of decoder
    // evidence and dropped at its 2.5 s deadline every time (BUG-MCDPSK-ACK-DROPPED).
    if (mode == protocol::WaveformMode::MC_DPSK) return frame_count >= 1;
    // OFDM singletons too: their only other proof would be the anchor - a frame decoded
    // at an accepted full anchor read as standalone - but frame-structure acquisition finds
    // EVERY connected group start (no chirp search), so an anchor can be a member that survived a
    // lost head; that proof needs a dual chirp (searchForSync), so the wire carries it.
    return frame_count >= 1 && protocol::isOFDMMode(mode) &&
           supports_data_preamble;
}

// Produce wire-owned DATA copies. The ARQ's serialized frames remain logical and
// byte-stable; a retry may regroup a seq at a different physical position, so every
// emission first clears the marker before stamping the exact final wire frame.
inline std::vector<Bytes> preparePhysicalBurstFrames(
    const std::vector<Bytes>& frames, bool stamp_physical_end) {
    std::vector<Bytes> wire_frames = frames;
    for (size_t i = 0; i < wire_frames.size(); ++i) {
        auto frame = protocol::v2::DataFrame::deserialize(wire_frames[i]);
        if (!frame || !protocol::v2::isDataFrame(frame->type)) {
            continue;
        }
        frame->flags = static_cast<uint8_t>(
            frame->flags & ~protocol::v2::Flags::PHYSICAL_BURST_END);
        if (stamp_physical_end && i + 1 == wire_frames.size()) {
            frame->flags = static_cast<uint8_t>(
                frame->flags | protocol::v2::Flags::PHYSICAL_BURST_END);
        }
        wire_frames[i] = frame->serialize();
    }
    return wire_frames;
}

inline bool hasPhysicalBurstEndMarker(bool decode_success,
                                      bool connected,
                                      bool is_ofdm,
                                      bool burst_transport,
                                      const Bytes& frame_data) {
    if (!decode_success || !connected || !is_ofdm || !burst_transport ||
        frame_data.size() < 4) {
        return false;
    }
    const auto header = protocol::v2::parseHeader(frame_data);
    return header.valid && !header.is_control &&
           protocol::v2::isDataFrame(header.type) &&
           (frame_data[protocol::v2::layout::header::kFlags] &
            protocol::v2::Flags::PHYSICAL_BURST_END) != 0;
}

// MC-DPSK DATA turns carry PHYSICAL_BURST_END on their last frame (every turn, singletons
// included — shouldStampPhysicalBurstEnd). A CRC-valid marked frame proves the peer's turn is
// over, so its ACK is a completed-turn ACK, not an asynchronous one.
inline bool hasMcDpskTurnEndMarker(bool decode_success,
                                   bool connected,
                                   bool is_mc_dpsk,
                                   const Bytes& frame_data) {
    if (!decode_success || !connected || !is_mc_dpsk || frame_data.size() < 4) {
        return false;
    }
    const auto header = protocol::v2::parseHeader(frame_data);
    return header.valid && !header.is_control &&
           protocol::v2::isDataFrame(header.type) &&
           (frame_data[protocol::v2::layout::header::kFlags] &
            protocol::v2::Flags::PHYSICAL_BURST_END) != 0;
}

inline bool shouldClearProvisionalBurstAirGate(bool decode_success,
                                               bool non_data_frame,
                                               bool gate_is_provisional,
                                               bool anchor_is_proven_full_chirp,
                                               uint64_t provisional_anchor_abs,
                                               uint64_t frame_sync_abs) {
    if (!decode_success || !gate_is_provisional) {
        return false;
    }
    // A classic frame decoded at the exact accepted anchor is a standalone
    // physical turn, even when its protocol flags are non-FINAL. A later light
    // frame belongs to the descriptor/marked-head-loss fallback and must retain
    // the original physical-air deadline. A protocol FINAL is only a logical
    // payload boundary: interleaver padding or other physical group members may
    // still follow it, so FINAL cannot authorize reverse egress. Control frames
    // are standalone on this classic decode route.
    return non_data_frame ||
           (anchor_is_proven_full_chirp &&
            frame_sync_abs == provisional_anchor_abs);
}

inline size_t consumedSamplesForDecodedFrame(bool success,
                                             bool is_ofdm,
                                             bool is_non_data_frame,
                                             int actual_codewords,
                                             size_t frame_len,
                                             size_t exact_codeword_samples) {
    if (success &&
        is_ofdm &&
        is_non_data_frame &&
        actual_codewords > 0 &&
        exact_codeword_samples < frame_len) {
        return exact_codeword_samples;
    }
    return frame_len;
}

}  // namespace streaming_frame_policy
}  // namespace gui
}  // namespace ultra
