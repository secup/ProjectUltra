#pragma once

#include "streaming_control_profile.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/types.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>

namespace ultra {
namespace gui {
namespace streaming_decode_policy {

// A decoded descriptor normally hands its trusted timing directly to the
// following light-LTS DATA marker. A sender-announced full current-group anchor
// is an explicit exception: retaining the light prediction would point inside
// the chirp prefix. Mode hops remain the other exception because their carrier
// geometry invalidates the warm channel state.
inline constexpr bool keepDescriptorWarmHandoff(bool phase_is_warm,
                                                float confidence,
                                                bool current_group_full_anchor,
                                                bool descriptor_mode_hop) {
    return phase_is_warm && confidence > 0.0f &&
           !current_group_full_anchor && !descriptor_mode_hop;
}

inline size_t estimateRobustOFDMControlSamples(size_t default_control_samples,
                                               Modulation data_mod,
                                               CodeRate data_rate,
                                               int carriers,
                                               int samples_per_symbol) {
    const auto control_profile =
        streaming_control_profile::profileForDataMode(data_mod);
    if (control_profile.modulation == data_mod && data_rate == control_profile.rate) {
        return default_control_samples;
    }

    if (carriers <= 0 || samples_per_symbol <= 0) {
        return default_control_samples;
    }

    constexpr int kLDPCCodewordBits = 648;
    const int control_pilot_spacing =
        streaming_control_profile::pilotSpacingForProfile(control_profile);
    const int bits_per_symbol = ofdm_link_adaptation::bitsPerOFDMSymbol(
        carriers, true, control_pilot_spacing, control_profile.modulation);
    if (bits_per_symbol <= 0) {
        return default_control_samples;
    }

    const int data_symbols = (kLDPCCodewordBits + bits_per_symbol - 1) / bits_per_symbol;
    const size_t robust_samples = static_cast<size_t>(2 + data_symbols) *
                                  static_cast<size_t>(samples_per_symbol);
    return std::max(default_control_samples, robust_samples);
}

enum class DecodeSampleMode {
    PendingCodewords,
    ConnectedOFDMPeek,
    ConnectedOFDMBurst,
    ControlPeek,
};

struct DecodeSampleRequirement {
    size_t samples = 0;
    DecodeSampleMode mode = DecodeSampleMode::ControlPeek;
};

// A frame wait gives up only on audio that is late: when the frame's samples are already in the
// ring it is decoded, whatever the clock says. The clock runs from the sync, so a requirement that
// shrinks after a long wait - a connected MC-DPSK receiver's first-frame slice (7.1 s at 4
// codewords), then the 3.6 s fixed CONNECT it turned out to be - would otherwise read as a timeout
// with every sample present, and a responder whose CONNECT_ACK was lost would never decode the
// initiator's repeats (GUI ITU Good 0 dB: a 7072 ms wait against a 5648 ms timeout).
inline constexpr bool frameWaitTimedOut(size_t available_samples, size_t required_samples,
                                        long long elapsed_ms, int timeout_ms) {
    return available_samples < required_samples && elapsed_ms > timeout_ms;
}

// An unmarked structure lock while a descriptor-declared group is known is taken for a member
// found after a missed head, and its readiness waits for the member's whole frame. That holds
// only inside the declared group's air span: the descriptor's end plus its group-start anchor
// (group_start_abs) and one member stride per declared frame, plus one stride for clock drift
// and the turn's lead-in. A lock past it is the NEXT turn - typically the next group's
// descriptor, a control frame - and waiting a data frame for it costs 6.1 s at 500 Hz QPSK R1/2
// (BUG-STRUCTURE-LOCK-STALE-GROUP-WAIT). No span known (frames <= 0): keep the member wait.
inline constexpr bool structureLockInDeclaredGroup(uint64_t lock_abs, uint64_t group_start_abs,
                                                   int declared_frames, size_t member_samples) {
    if (declared_frames <= 0 || member_samples == 0) return true;
    const uint64_t span = static_cast<uint64_t>(declared_frames + 1) *
                          static_cast<uint64_t>(member_samples);
    return lock_abs < group_start_abs + span;
}

// Which member of a descriptor-declared group a late join landed on (BUG-LATE-JOIN-MEMBER-INDEX).
// The descriptor places its group's first member LTS exactly (its own frame's end, behind the chirp
// when it announces a full anchor) and every member is one stride long, so a member's LTS lies a
// whole number of strides from it. The index is that number when the lock is within a quarter
// stride of it (a sync lock is within a CP; the session's clock drift over a group is a few samples)
// and inside the declared group; -1 otherwise - no geometry, or a lock that belongs to no member of
// that group (a stale descriptor's): the head is then filled at finalize, as before.
inline int lateJoinMemberIndex(uint64_t lock_abs, uint64_t first_lts_abs, size_t stride,
                               int declared_frames) {
    if (first_lts_abs == 0 || stride == 0 || declared_frames <= 0) return -1;
    const double strides = (static_cast<double>(lock_abs) - static_cast<double>(first_lts_abs)) /
                           static_cast<double>(stride);
    const double k = strides < 0.0 ? -static_cast<double>(static_cast<long long>(-strides + 0.5))
                                   : static_cast<double>(static_cast<long long>(strides + 0.5));
    if (k < 0.0 || k >= static_cast<double>(declared_frames)) return -1;
    if (strides - k > 0.25 || k - strides > 0.25) return -1;
    return static_cast<int>(k);
}

inline bool hasSubFixedFrameSoftBits(size_t soft_bits,
                                     int fixed_frame_codewords,
                                     size_t ldpc_block_bits) {
    if (fixed_frame_codewords <= 0 || ldpc_block_bits == 0) {
        return false;
    }

    const size_t fixed_frame_bits =
        static_cast<size_t>(fixed_frame_codewords) * ldpc_block_bits;
    return soft_bits >= ldpc_block_bits && soft_bits < fixed_frame_bits;
}

// burst_regime_active means "in a burst file-transfer" (burst_transport_rx_).
// burst_latched means "the negated-LTS group-start
// marker was detected". A group-start data frame is sized as a FULL data frame (not a
// control peek) whenever a marker is latched in the burst regime — this holds whether
// or not the group's bytes are interleaved, because the encoder emits the marker for
// every group regardless (gated on the interleave flag, interleave-off groups would be
// mis-sized as control peeks and never decode).
inline DecodeSampleRequirement selectDecodeSampleRequirement(int pending_total_cw,
                                                             bool is_ofdm,
                                                             bool connected,
                                                             bool burst_regime_active,
                                                             bool burst_latched,
                                                             size_t pending_cw_samples,
                                                             size_t ofdm_control_samples,
                                                             size_t full_frame_samples,
                                                             size_t control_frame_samples) {
    if (pending_total_cw > 0) {
        return {pending_cw_samples, DecodeSampleMode::PendingCodewords};
    }

    if (is_ofdm && connected) {
        if (burst_regime_active && burst_latched) {
            return {full_frame_samples, DecodeSampleMode::ConnectedOFDMBurst};
        }
        return {ofdm_control_samples, DecodeSampleMode::ConnectedOFDMPeek};
    }

    return {control_frame_samples, DecodeSampleMode::ControlPeek};
}

// A requirement that slices a whole DATA frame (a declared or escalated codeword count, or a
// marked group head), as opposed to a control-sized peek.
inline bool isFullFrameRequirement(DecodeSampleMode mode) {
    return mode == DecodeSampleMode::PendingCodewords ||
           mode == DecodeSampleMode::ConnectedOFDMBurst;
}

}  // namespace streaming_decode_policy
}  // namespace gui
}  // namespace ultra
