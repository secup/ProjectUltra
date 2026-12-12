// StreamingDecoder - what the streaming_*_decode.cpp translation units share: the frame decode's
// per-frame state (FrameDecodeAttempt, handed between decodeCurrentFrame's stages in either file),
// the frame's sample requirement (FrameSampleRequirement, also read by the readiness gate in
// streaming_sync_acquisition.cpp) and stateless inline helpers. Private to src/gui/modem.
#pragma once

#include "streaming_decoder.hpp"
#include "protocol/frame_v2.hpp"
#include "streaming_decode_policy.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace ultra {
namespace gui {

namespace v2 = protocol::v2;  // same alias as the including .cpp files
namespace decode_policy = streaming_decode_policy;

// A frame's sample requirement after a sync (frameSampleRequirement): what the readiness gate waits
// for and what the decode slices, and what the computation read on the way.
struct StreamingDecoder::FrameSampleRequirement {
    bool control_only_receive = false;  // connected OFDM in a teardown: control frames only
    bool burst_latched = false;         // a group-start marker is latched
    bool burst_regime_active = false;
    decode_policy::DecodeSampleRequirement requirement;
    size_t full_frame_samples = 0;     // one whole data frame (connected OFDM, else 0)
    size_t control_frame_samples = 0;  // the MC-DPSK control peek / 16-FSK look-ahead span
    // Monitor only (setMonitorRungLadder): the rung in use's frame span when the requirement was
    // lengthened to hold the longest frame of the session's ladder; 0 otherwise.
    size_t monitor_in_use_samples = 0;
};

// One frame's decode in decodeCurrentFrame: its slice of the ring and what each stage learns about
// it, handed from stage to stage.
struct StreamingDecoder::FrameDecodeAttempt {
    uint32_t gen_at_start = 0;  // reset_generation_ when the decode began (resetDuringDecode)
    bool is_ofdm = false;
    // The sample requirement (selectFrameSampleRequirement, from frameSampleRequirement).
    bool control_only_receive = false;
    bool burst_latched = false;  // a group-start marker is latched
    bool burst_regime_active = false;
    decode_policy::DecodeSampleRequirement requirement;
    size_t control_frame_samples = 0;
    // The slice (copyFrameFromRing); the burst-marker and sync-recovery retries move it.
    std::vector<float> frame_buffer;
    size_t frame_len = 0;
    size_t frame_sync_abs = 0;
    bool frame_truncated = false;
    float decode_cfo = 0.0f;
    // The lock's training and the window after it (prepareLockWindow), for the gap reading.
    size_t lock_training_skip = 0;
    size_t lock_check_samples = 0;
    // The data demodulation (demodulateDataFrame).
    std::chrono::steady_clock::time_point decode_start;
    int expected_codewords = 0;
    bool burst_marker = false;
    std::vector<float> soft_bits;
    // The frame's CFO-step hypothesis (frameCfoStepHypothesisHz), taken right after its data
    // demodulation, before any recovery re-demodulates it; NaN when none.
    float cfo_step_hz = std::numeric_limits<float>::quiet_NaN();
    // The hypothesis is the frame's pilot-phase slope (frameCpeCfoHypothesisHz), not its LTS pair:
    // the re-demodulation holds the LTS stage (the pair is the coarser reading).
    bool cfo_step_from_cpe = false;
    // An MC-DPSK frame header found only at the frame's chirp reading (decodeMcDpskFrameAtOtherRung):
    // the step is adopted when the frame then decodes (decodeCurrentFrame).
    float mc_step_cfo_hz = std::numeric_limits<float>::quiet_NaN();
    // BUG-MCDPSK-LOST-FIRST-FRAME-LOSES-BURST: set when this burst's first frame is a lost compact
    // DATA frame (a frame's energy, no decode at any rung); the burst then continues at its fixed
    // positions once the v2 path below has also failed (a 16-FSK control frame decodes there).
    bool mc_lost_compact_first_frame = false;
    // The decode (decodeFrame and the recoveries after it).
    CodeRate rate = CodeRate::R1_4;
    DecodeResult result;
    bool result_ready = false;  // the rung-trial stage already decoded the frame
    // Hypothesis families (bit = Hypothesis) that kept this frame's attempt without a CRC
    // (kAcceptsWithoutCrc): credited `decoded` when the frame then passes its CRC.
    uint32_t credit_on_crc = 0;
    bool is_non_data_frame = false;
    // Monitor only (setMonitorRungLadder): the rung in use's frame span when the slice was
    // lengthened to hold the longest frame of the session's ladder; 0 otherwise.
    size_t monitor_in_use_samples = 0;
};

inline bool decodedFrameHasMoreFrag(const DecodeResult& result) {
    if (result.frame_data.size() >= 4) {
        return (result.frame_data[3] & v2::Flags::MORE_FRAG) != 0;
    }
    return false;
}

} // namespace gui
} // namespace ultra
