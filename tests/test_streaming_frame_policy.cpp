#include "gui/modem/streaming_frame_policy.hpp"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

using namespace ultra::gui::streaming_frame_policy;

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

#define CHECK_CLOSE(actual, expected, tol, msg) \
    CHECK(std::abs((actual) - (expected)) <= (tol), msg)

void test_rms_and_chirp_signature() {
    CHECK(rms(nullptr, 4) == 0.0f, "null RMS span should be safe");
    const float values[] = {1.0f, -1.0f, 1.0f, -1.0f};
    CHECK_CLOSE(rms(values, 4), 1.0f, 0.0001f, "RMS of unit samples");

    // The connected MC-DPSK OFDM-anchor test reads the lock's chirp signature (the PING verdicts that
    // also read it were removed 2026-12-10: the CONNECT opens the call).
    CHECK(!chirpSignatureReal(0.0f, 8.3f), "correlation 0 = no chirp detected");
    CHECK(!chirpSignatureReal(0.19f, kChirpMaxCfoHz + 0.1f),
          "a dual chirp implying a CFO beyond the acquisition range is not real");
    CHECK(chirpSignatureReal(0.19f, -kChirpMaxCfoHz), "exactly the acquisition range still counts");
    // BUG-CFO-ACQUISITION-50HZ: a wideband link 73 Hz off (a 5 ppm receiver clock on 20m) is inside
    // the +-100 Hz wideband range; the narrowband range stays +-50 Hz.
    CHECK(chirpSignatureReal(0.19f, 73.0f), "a 73 Hz wideband chirp is a real chirp signature");
    CHECK(!chirpSignatureReal(0.19f, 73.0f, ultra::sync::kNarrowbandCfoAcquisitionRangeHz),
          "a narrowband chirp implying 73 Hz is not");
    CHECK(ultra::sync::cfoAcquisitionRangeHzForChirp(1250.0f, 1750.0f) == 50.0f &&
              ultra::sync::cfoAcquisitionRangeHzForChirp(300.0f, 2700.0f) == 100.0f,
          "the range follows the chirp's sweep");
    // BUG-NARROW-PING-GAP: the bound is an offset in Hz, whatever the chirp's sweep rate. A 7.3 Hz
    // narrowband handshake chirp (500 Hz in 1 s, 96 samples/Hz) spreads its up/down pair by 1402
    // samples, beyond the old 1000-sample bound written for the wideband chirp (10 samples/Hz).
    CHECK(chirpSignatureReal(0.19f, 1402.0f / (2.0f * 96.0f),
                             ultra::sync::kNarrowbandCfoAcquisitionRangeHz),
          "a narrowband chirp at 7.3 Hz is a real chirp signature (1402-sample gap error)");
}

void test_false_lock_advance() {
    CHECK(falseOFDMLockAdvanceSamples(10000, 0) == kDefaultFalseLockAdvanceSamples,
          "missing preamble estimate should use default false-lock advance");
    CHECK(falseOFDMLockAdvanceSamples(10000, 800) == kMinFalseLockAdvanceSamples,
          "short preamble should respect minimum false-lock advance");
    CHECK(falseOFDMLockAdvanceSamples(10000, 3000) == 1500,
          "false-lock advance should use half data preamble when larger");
    CHECK(falseOFDMLockAdvanceSamples(700, 3000) == 700,
          "false-lock advance should not exceed copied frame length");
}

void test_control_first_peek_policy() {
    CHECK(shouldRunControlFirstOFDMPeek(0, true, true, 9000, 9000),
          "connected OFDM first pass within control size should peek");
    CHECK(!shouldRunControlFirstOFDMPeek(1, true, true, 9000, 9000),
          "pending codewords should not run control-first peek");
    CHECK(!shouldRunControlFirstOFDMPeek(0, false, true, 9000, 9000),
          "non-OFDM should not run OFDM control-first peek");
    CHECK(!shouldRunControlFirstOFDMPeek(0, true, false, 9000, 9000),
          "disconnected path should not run connected control-first peek");
    CHECK(!shouldRunControlFirstOFDMPeek(0, true, true, 9001, 9000),
          "full-frame sample count should not run control-first peek");
}

void test_sync_recovery_gate() {
    CHECK(!allowSyncRecovery(kMinSyncRecoveryCorrelation - 0.001f),
          "sync recovery should reject below threshold");
    CHECK(allowSyncRecovery(kMinSyncRecoveryCorrelation),
          "sync recovery should allow exact threshold");
    CHECK(allowSyncRecovery(kMinSyncRecoveryCorrelation + 0.1f),
          "sync recovery should allow strong correlation");
}

void test_burst_descriptor_anchor_flags_match_current_group() {
    namespace v2 = ultra::protocol::v2;

    const uint8_t light = burstDescriptorFlags(
        /*carrier_ldpc=*/true, /*current_group_full_anchor=*/false);
    CHECK((light & v2::ControlFrame::BURST_FLAG_CARRIER_LDPC) != 0,
          "carrier-LDPC descriptor bit should remain independent");
    CHECK((light & v2::ControlFrame::BURST_FLAG_CURRENT_GROUP_FULL_ANCHOR) == 0,
          "steady warm group must announce a light current DATA anchor");

    const uint8_t repair = burstDescriptorFlags(
        /*carrier_ldpc=*/false, /*current_group_full_anchor=*/true);
    CHECK((repair & 0x05) == 0,
          "the reserved descriptor bits (0x01, 0x04) must stay clear");
    CHECK((repair & v2::ControlFrame::BURST_FLAG_CURRENT_GROUP_FULL_ANCHOR) != 0,
          "timeout repair must announce its full current DATA anchor");
}

void test_non_data_frame_detection() {
    std::vector<uint8_t> too_short = {0x55, 0x4c};
    CHECK(!isNonDataFrame(true, too_short.data(), too_short.size()),
          "short frame should not classify as non-data");
    CHECK(!isNonDataFrame(false, nullptr, 0),
          "failed decode should not classify as non-data");

    std::vector<uint8_t> ack = {0x55, 0x4c,
        static_cast<uint8_t>(ultra::protocol::v2::FrameType::ACK)};
    CHECK(isNonDataFrame(true, ack.data(), ack.size()), "ACK should classify as non-data");

    std::vector<uint8_t> connect = {0x55, 0x4c,
        static_cast<uint8_t>(ultra::protocol::v2::FrameType::CONNECT)};
    CHECK(isNonDataFrame(true, connect.data(), connect.size()),
          "CONNECT should classify as non-data");

    std::vector<uint8_t> data = {0x55, 0x4c,
        static_cast<uint8_t>(ultra::protocol::v2::FrameType::DATA)};
    CHECK(!isNonDataFrame(true, data.data(), data.size()), "DATA should not classify as non-data");
}

void test_consumed_samples_policy() {
    CHECK(consumedSamplesForDecodedFrame(true, true, true, 1, 12000, 4000) == 4000,
          "successful OFDM non-data frame should use exact CW sample count");
    CHECK(consumedSamplesForDecodedFrame(true, true, true, 1, 12000, 14000) == 12000,
          "exact count should not extend consumed samples");
    CHECK(consumedSamplesForDecodedFrame(true, true, true, 0, 12000, 4000) == 12000,
          "zero codewords should keep copied frame length");
    CHECK(consumedSamplesForDecodedFrame(true, false, true, 1, 12000, 4000) == 12000,
          "non-OFDM path should keep copied frame length");
    CHECK(consumedSamplesForDecodedFrame(true, true, false, 1, 12000, 4000) == 12000,
          "data frame should keep copied frame length");
    CHECK(consumedSamplesForDecodedFrame(false, true, true, 1, 12000, 4000) == 12000,
          "failed decode should keep copied frame length");
}

void test_provisional_burst_air_gate_policy() {
    constexpr uint64_t kAnchor = 48000;
    constexpr uint64_t kLaterLightFrame = kAnchor + 59360;

    CHECK(shouldClearProvisionalBurstAirGate(
              true, false, true, true, kAnchor, kAnchor),
          "non-FINAL singleton decoded at the accepted full anchor should clear");
    CHECK(!shouldClearProvisionalBurstAirGate(
               true, false, true, true, kAnchor, kLaterLightFrame),
          "later light DATA after a lost anchored head must retain the air gate");
    CHECK(!shouldClearProvisionalBurstAirGate(
               true, false, true, true, kAnchor, kLaterLightFrame),
          "logical FINAL on a later group member must retain the physical air gate");
    CHECK(!shouldClearProvisionalBurstAirGate(
               true, false, true, false, kAnchor, kAnchor),
          "DATA-sync fallback at its own provisional anchor is not singleton proof");
    CHECK(shouldClearProvisionalBurstAirGate(
              true, true, true, false, kAnchor, kLaterLightFrame),
          "standalone control should clear even on a later sync");
    CHECK(!shouldClearProvisionalBurstAirGate(
               false, false, true, true, kAnchor, kAnchor),
          "failed decode cannot prove a standalone tail");
    CHECK(!shouldClearProvisionalBurstAirGate(
               true, false, false, true, kAnchor, kAnchor),
          "an exact group gate must not be cleared by provisional policy");
}

void test_physical_burst_end_wire_policy() {
    namespace v2 = ultra::protocol::v2;

    CHECK(shouldStampPhysicalBurstEnd(
              2, ultra::protocol::WaveformMode::OFDM_CHIRP,
              /*supports_data_preamble=*/true),
          "multi-frame OFDM should stamp a physical tail");
    CHECK(shouldStampPhysicalBurstEnd(
              1, ultra::protocol::WaveformMode::OFDM_CHIRP, true),
          "an OFDM singleton stamps too: a structure-acquired anchor cannot prove it standalone");
    // BUG-MCDPSK-ACK-DROPPED: MC-DPSK marks EVERY physical DATA turn, singletons included.
    // Its only other end-of-turn signal (no continuation header one codeword later) comes
    // after the last frame's ACK was requested, which then could only be dropped.
    CHECK(shouldStampPhysicalBurstEnd(
              2, ultra::protocol::WaveformMode::MC_DPSK, true),
          "a multi-frame MC-DPSK turn stamps its last frame");
    CHECK(shouldStampPhysicalBurstEnd(
              1, ultra::protocol::WaveformMode::MC_DPSK, false),
          "an MC-DPSK singleton is a whole physical turn and stamps too");

    auto first = v2::makeFixedDataFrame(
        "ALPHA", "BRAVO", 10, ultra::Bytes{0x10}, ultra::CodeRate::R1_2, 4);
    auto last = v2::makeFixedDataFrame(
        "ALPHA", "BRAVO", 11, ultra::Bytes{0x11}, ultra::CodeRate::R1_2, 4);
    // Simulate a stale upstream bit: encoder sanitation must own physical status.
    first.flags |= v2::Flags::PHYSICAL_BURST_END;
    const std::vector<ultra::Bytes> logical{first.serialize(), last.serialize()};
    const auto wire = preparePhysicalBurstFrames(logical, /*stamp_physical_end=*/true);

    CHECK(logical[0] == first.serialize(),
          "wire stamping must not mutate the ARQ-owned logical frame");
    auto wire_first = v2::DataFrame::deserialize(wire[0]);
    auto wire_last = v2::DataFrame::deserialize(wire[1]);
    CHECK(wire_first && wire_last, "stamped wire frames must retain valid CRCs");
    CHECK((wire_first->flags & v2::Flags::PHYSICAL_BURST_END) == 0,
          "stale marker must be cleared from every non-tail frame");
    CHECK((wire_last->flags & v2::Flags::PHYSICAL_BURST_END) != 0,
          "only the exact final wire frame carries physical-end proof");
    CHECK(hasPhysicalBurstEndMarker(
              true, true, true, true, wire[1]),
          "a valid connected OFDM burst tail should be recognized");
    CHECK(!hasPhysicalBurstEndMarker(
               true, true, true, true, wire[0]),
          "an earlier member must not be recognized as a tail");
    CHECK(!hasPhysicalBurstEndMarker(
               true, false, true, true, wire[1]),
          "disconnected traffic cannot authorize burst-tail reverse egress");
    // MC-DPSK receiver: the same CRC-valid marker proves the peer's turn ended.
    CHECK(hasMcDpskTurnEndMarker(true, true, /*is_mc_dpsk=*/true, wire[1]),
          "a marked MC-DPSK DATA frame proves the turn is complete");
    CHECK(!hasMcDpskTurnEndMarker(true, true, true, wire[0]),
          "an unmarked MC-DPSK member is not a turn end");
    CHECK(!hasMcDpskTurnEndMarker(false, true, true, wire[1]),
          "a failed decode proves nothing");
    CHECK(!hasMcDpskTurnEndMarker(true, true, /*is_mc_dpsk=*/false, wire[1]),
          "the MC-DPSK rule never applies to OFDM traffic");
    CHECK(!hasMcDpskTurnEndMarker(true, false, true, wire[1]),
          "disconnected traffic cannot authorize reverse egress");

    const auto sanitized =
        preparePhysicalBurstFrames(logical, /*stamp_physical_end=*/false);
    auto sanitized_first = v2::DataFrame::deserialize(sanitized[0]);
    auto sanitized_last = v2::DataFrame::deserialize(sanitized[1]);
    CHECK(sanitized_first && sanitized_last,
          "non-marker sanitation must retain valid DATA frames");
    CHECK(((sanitized_first->flags | sanitized_last->flags) &
           v2::Flags::PHYSICAL_BURST_END) == 0,
          "non-eligible transports must clear all stale physical markers");
}

}  // namespace


int main() {
    test_rms_and_chirp_signature();
    test_false_lock_advance();
    test_control_first_peek_policy();
    test_sync_recovery_gate();
    test_burst_descriptor_anchor_flags_match_current_group();
    test_non_data_frame_detection();
    test_consumed_samples_policy();
    test_provisional_burst_air_gate_policy();
    test_physical_burst_end_wire_policy();

    if (tests_failed != 0) {
        std::cout << "StreamingFramePolicy: " << (tests_run - tests_failed)
                  << "/" << tests_run << " passed\n";
        return 1;
    }

    std::cout << "StreamingFramePolicy: " << tests_run << "/" << tests_run << " passed\n";
    return 0;
}
