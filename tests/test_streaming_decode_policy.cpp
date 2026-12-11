#include "gui/modem/streaming_decode_policy.hpp"

#include <iostream>

using namespace ultra;
using namespace ultra::gui::streaming_decode_policy;
using namespace ultra::gui;

namespace {

int tests_run = 0;
int tests_failed = 0;

#define CHECK(cond, msg) \
    do { \
        ++tests_run; \
        if (!(cond)) { \
            ++tests_failed; \
            std::cout << "FAIL: " << msg << "\n"; \
            return; \
        } \
    } while (0)

// BUG-STRUCTURE-LOCK-STALE-GROUP-WAIT: an unmarked structure lock waits for a member's whole frame
// only inside the declared group's span (start + (N+1) strides); past it, it is the next turn.
void test_structure_lock_member_wait_is_bounded_by_the_declared_group() {
    constexpr uint64_t start = 1000000;
    constexpr size_t member = 48000;  // a 1 s member frame
    CHECK(structureLockInDeclaredGroup(start + 2 * member, start, 4, member),
          "a lock among the declared members waits for its frame");
    CHECK(structureLockInDeclaredGroup(start + 4 * member + 100, start, 4, member),
          "one stride of drift past the last member still counts as a member");
    CHECK(!structureLockInDeclaredGroup(start + 5 * member, start, 4, member),
          "past the group plus one stride: the next turn, no member wait");
    CHECK(!structureLockInDeclaredGroup(start + 60 * member, start, 4, member),
          "a lock a minute later is never a member of an old group");
    CHECK(structureLockInDeclaredGroup(start + 60 * member, start, 0, member),
          "no declared span known: keep the member wait");
}

// BUG-LATE-JOIN-MEMBER-INDEX: a late join's member index from the descriptor's geometry. The case
// that found it: a 500 Hz 16QAM R2/3 group (2 members of 226240 samples) whose first member faded
// out; the structure lock found the second at 438573 against the descriptor-placed first LTS 212271.
void test_late_join_member_index_from_the_descriptor_geometry() {
    constexpr uint64_t first = 212271;
    constexpr size_t stride = 226240;
    CHECK(lateJoinMemberIndex(438573, first, stride, 2) == 1,
          "the lock one stride after the first LTS is the second member");
    CHECK(lateJoinMemberIndex(first + 13, first, stride, 2) == 0, "at the first LTS: member 0");
    CHECK(lateJoinMemberIndex(first + 3 * stride - 400, first, stride, 4) == 3,
          "a few hundred samples of drift still names the member");
    CHECK(lateJoinMemberIndex(first + stride + stride / 2, first, stride, 4) == -1,
          "half a stride off every member: no member, the old tail-anchored finalize");
    CHECK(lateJoinMemberIndex(first + 2 * stride, first, stride, 2) == -1,
          "past the declared group (a stale descriptor's): no member");
    CHECK(lateJoinMemberIndex(first - stride, first, stride, 2) == -1, "before the group: no member");
    CHECK(lateJoinMemberIndex(438573, 0, stride, 2) == -1, "no descriptor geometry: unknown");
}

// The frame wait times out only while samples are missing (BUG-MCDPSK-CONNECT-AFTER-DQPSK-PICK:
// a fixed CONNECT re-armed after a 7.1 s first-frame slice, its 175104 samples already in the ring).
void test_frame_wait_times_out_only_on_missing_audio() {
    CHECK(!frameWaitTimedOut(340992, 175104, 7072, 5648),
          "samples present: decode, whatever the clock says");
    CHECK(frameWaitTimedOut(100000, 175104, 7072, 5648),
          "samples missing past the budget: give up");
    CHECK(!frameWaitTimedOut(100000, 175104, 3000, 5648),
          "samples missing within the budget: keep waiting");
    CHECK(!frameWaitTimedOut(175104, 175104, 60000, 5648), "exactly enough is enough");
}

void test_robust_ofdm_control_samples() {
    // OFDM is coherent-only (thread A): control frames always ride coherent
    // QPSK R1/4, regardless of the (coherent) data modulation.
    const auto qpsk_control =
        streaming_control_profile::profileForDataMode(Modulation::QPSK);
    CHECK(qpsk_control.modulation == Modulation::QPSK,
          "OFDM control should always be coherent QPSK");
    CHECK(qpsk_control.rate == CodeRate::R1_4,
          "OFDM control should retain hardened R1/4 FEC");

    // Native QPSK R1/4 data: the control profile already matches the data
    // profile, so the robust estimate is exactly the waveform default.
    CHECK(estimateRobustOFDMControlSamples(8000, Modulation::QPSK, CodeRate::R1_4, 59, 1152) == 8000,
          "native QPSK R1/4 data should use the waveform control default");

    // Higher coherent rungs differ from the QPSK R1/4 control profile, so the
    // peek is sized for a full QPSK R1/4 control codeword.
    const size_t robust_qpsk = estimateRobustOFDMControlSamples(
        8000, Modulation::QPSK, CodeRate::R2_3, 59, 1152);
    CHECK(robust_qpsk == 10368,
          "QPSK R2/3 data should reserve enough samples for QPSK R1/4 control");

    CHECK(estimateRobustOFDMControlSamples(12000, Modulation::QAM16, CodeRate::R2_3, 59, 1152) == 12000,
          "robust estimate should never reduce waveform default");
    CHECK(estimateRobustOFDMControlSamples(8000, Modulation::QAM16, CodeRate::R2_3, 0, 1152) == 8000,
          "invalid carrier count should fall back to waveform default");
    CHECK(estimateRobustOFDMControlSamples(8000, Modulation::QAM16, CodeRate::R2_3, 59, 0) == 8000,
          "invalid symbol size should fall back to waveform default");
}

void test_decode_sample_requirement_selection() {
    auto pending = selectDecodeSampleRequirement(
        4, true, true, true, true,
        44000, 11000, 50000, 9000);
    CHECK(pending.samples == 44000, "known pending CW count should use exact pending sample count");
    CHECK(pending.mode == DecodeSampleMode::PendingCodewords, "pending mode");

    auto ofdm_peek = selectDecodeSampleRequirement(
        0, true, true, true, false,
        0, 11000, 50000, 9000);
    CHECK(ofdm_peek.samples == 11000, "connected OFDM should first use robust control peek");
    CHECK(ofdm_peek.mode == DecodeSampleMode::ConnectedOFDMPeek, "OFDM peek mode");

    auto burst = selectDecodeSampleRequirement(
        0, true, true, true, true,
        0, 11000, 50000, 9000);
    CHECK(burst.samples == 50000, "latched burst marker should require full frame samples");
    CHECK(burst.mode == DecodeSampleMode::ConnectedOFDMBurst, "burst mode");

    auto burst_disabled = selectDecodeSampleRequirement(
        0, true, true, false, true,
        0, 11000, 50000, 9000);
    CHECK(burst_disabled.samples == 11000, "burst marker should be ignored when not in the burst-transport regime");

    auto mcdpsk = selectDecodeSampleRequirement(
        0, false, true, false, false,
        0, 11000, 50000, 9000);
    CHECK(mcdpsk.samples == 9000, "MC-DPSK should use control/header peek samples");
    CHECK(mcdpsk.mode == DecodeSampleMode::ControlPeek, "MC-DPSK control mode");

    auto disconnected_ofdm = selectDecodeSampleRequirement(
        0, true, false, true, true,
        0, 11000, 50000, 9000);
    CHECK(disconnected_ofdm.samples == 9000, "disconnected path should use control/header peek samples");
}

void test_qam16_control_peek_is_subfixed() {
    constexpr size_t LDPC_BLOCK = 648;
    constexpr int CARRIERS = 59;
    constexpr int SAMPLES_PER_SYMBOL = 1152;
    constexpr int FIXED_CW = 4;

    const int qam16_bits_per_symbol =
        ofdm_link_adaptation::bitsPerOFDMSymbol(CARRIERS, true, 5, Modulation::QAM16);
    const size_t qam16_control_symbols =
        2 + ((LDPC_BLOCK + qam16_bits_per_symbol - 1) / qam16_bits_per_symbol);
    const size_t qam16_control_default = qam16_control_symbols * SAMPLES_PER_SYMBOL;
    const size_t robust_samples = estimateRobustOFDMControlSamples(
        qam16_control_default, Modulation::QAM16, CodeRate::R1_2,
        CARRIERS, SAMPLES_PER_SYMBOL);
    CHECK(robust_samples == 10368,
          "QAM16 data mode should use the robust coherent-QPSK control-sized peek");

    const size_t data_symbols =
        robust_samples / static_cast<size_t>(SAMPLES_PER_SYMBOL) - 2;
    const size_t rounded_soft_bits =
        (data_symbols * static_cast<size_t>(qam16_bits_per_symbol) / LDPC_BLOCK) * LDPC_BLOCK;

    CHECK(rounded_soft_bits == 2 * LDPC_BLOCK,
          "QAM16 control-sized peek should yield exactly two complete CWs");
    CHECK(hasSubFixedFrameSoftBits(rounded_soft_bits, FIXED_CW, LDPC_BLOCK),
          "two complete CWs should still escalate for a 4-CW fixed frame");
    CHECK(!hasSubFixedFrameSoftBits(FIXED_CW * LDPC_BLOCK, FIXED_CW, LDPC_BLOCK),
          "a full fixed-frame soft-bit buffer should not be treated as a peek");
}

void test_descriptor_current_anchor_controls_warm_handoff() {
    CHECK(keepDescriptorWarmHandoff(
              /*phase_is_warm=*/true, /*confidence=*/0.5f,
              /*current_group_full_anchor=*/false,
              /*descriptor_mode_hop=*/false),
          "steady same-mode descriptor should keep its warm light-LTS handoff");
    CHECK(!keepDescriptorWarmHandoff(
               /*phase_is_warm=*/true, /*confidence=*/0.5f,
               /*current_group_full_anchor=*/true,
               /*descriptor_mode_hop=*/false),
          "announced full current-group anchor must disable the light prediction");
    CHECK(!keepDescriptorWarmHandoff(
               /*phase_is_warm=*/true, /*confidence=*/0.5f,
               /*current_group_full_anchor=*/false,
               /*descriptor_mode_hop=*/true),
          "mode-hop descriptor must still demote warm handoff");
    CHECK(!keepDescriptorWarmHandoff(
               /*phase_is_warm=*/false, /*confidence=*/0.5f,
               /*current_group_full_anchor=*/false,
               /*descriptor_mode_hop=*/false),
          "cold descriptor state must require full acquisition");
}

}  // namespace

int main() {
    test_frame_wait_times_out_only_on_missing_audio();
    test_structure_lock_member_wait_is_bounded_by_the_declared_group();
    test_late_join_member_index_from_the_descriptor_geometry();
    test_robust_ofdm_control_samples();
    test_decode_sample_requirement_selection();
    test_qam16_control_peek_is_subfixed();
    test_descriptor_current_anchor_controls_warm_handoff();

    if (tests_failed != 0) {
        std::cout << "StreamingDecodePolicy: " << (tests_run - tests_failed)
                  << "/" << tests_run << " passed\n";
        return 1;
    }

    std::cout << "StreamingDecodePolicy: " << tests_run << "/" << tests_run << " passed\n";
    return 0;
}
