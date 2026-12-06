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

void test_rms_and_ping_detection() {
    CHECK(rms(nullptr, 4) == 0.0f, "null RMS span should be safe");
    const float values[] = {1.0f, -1.0f, 1.0f, -1.0f};
    CHECK_CLOSE(rms(values, 4), 1.0f, 0.0001f, "RMS of unit samples");

    std::vector<float> ping(kPingTrainingSkipSamples + kPingRMSCheckSamples, 0.0f);
    for (size_t i = 0; i < kPingTrainingSkipSamples; ++i) {
        ping[i] = 1.0f;
    }
    for (size_t i = kPingTrainingSkipSamples; i < ping.size(); ++i) {
        ping[i] = 0.2f;
    }
    auto ping_decision = evaluatePingRMS(ping.data(), ping.size());
    CHECK(ping_decision.is_ping, "low data/training RMS ratio should be ping");
    CHECK_CLOSE(ping_decision.ratio, 0.2f, 0.0001f, "ping RMS ratio");

    std::vector<float> data(kPingTrainingSkipSamples + kPingRMSCheckSamples, 1.0f);
    auto data_decision = evaluatePingRMS(data.data(), data.size());
    CHECK(!data_decision.is_ping, "data energy after training should not be ping");
    CHECK_CLOSE(data_decision.ratio, 1.0f, 0.0001f, "data RMS ratio");

    // BUG-SYNC-CURSOR-AHEAD: an EMPTY buffer (nullptr, 0 samples) must NOT classify as a
    // PING. "No data at all" must not be the strongest possible ping evidence, which it is
    // if rms()==0 forces ratio=0 and trivially clears kPingMaxDataToTrainingRMSRatio.
    //
    // evaluatePingRMS is a test-only convenience wrapper; the production entry point is
    // evaluatePingFrame (streaming_ofdm_decode.cpp).
    auto silent = evaluatePingRMS(nullptr, 0);
    CHECK(silent.buffer_invalid, "an empty buffer is invalid input, not a signal");
    CHECK(!silent.is_ping,
          "an empty buffer must NOT classify as a ping — nothing was measured");
}

void test_ping_chirp_lock_fallback() {
    std::vector<float> busy_band(kPingTrainingSkipSamples + kPingRMSCheckSamples, 1.0f);

    auto no_lock = evaluatePingFrame(
        busy_band.data(), busy_band.size(),
        kPingTrainingSkipSamples, kPingRMSCheckSamples,
        0.0f, 8.3f,
        false, false);
    CHECK(!no_lock.is_ping, "chirp fallback needs a detected chirp (correlation 0 = none)");

    auto wide_gap = evaluatePingFrame(
        busy_band.data(), busy_band.size(),
        kPingTrainingSkipSamples, kPingRMSCheckSamples,
        0.19f, kPingMaxChirpCfoHz + 0.1f,
        false, false);
    CHECK(!wide_gap.is_ping,
          "chirp fallback should reject a dual chirp implying a CFO beyond the acquisition range");
    // BUG-CFO-ACQUISITION-50HZ: a wideband link 73 Hz off (a 5 ppm receiver clock on 20m) is inside
    // the +-100 Hz wideband range; the narrowband range stays +-50 Hz.
    auto off73 = evaluatePingFrame(
        busy_band.data(), busy_band.size(),
        kPingTrainingSkipSamples, kPingRMSCheckSamples,
        0.19f, 73.0f,
        false, false, false);
    CHECK(off73.ping_by_chirp_lock, "a 73 Hz wideband chirp is a real chirp signature");
    CHECK(!chirpSignatureReal(0.19f, 73.0f, ultra::sync::kNarrowbandCfoAcquisitionRangeHz),
          "a narrowband chirp implying 73 Hz is not");
    CHECK(ultra::sync::cfoAcquisitionRangeHzForChirp(1250.0f, 1750.0f) == 50.0f &&
              ultra::sync::cfoAcquisitionRangeHzForChirp(300.0f, 2700.0f) == 100.0f,
          "the range follows the chirp's sweep");

    // BUG-NARROW-PING-GAP: the bound is an offset in Hz, whatever the chirp's sweep rate. A 7.3 Hz
    // narrowband handshake chirp (500 Hz in 1 s, 96 samples/Hz) spreads its up/down pair by 1402
    // samples, beyond the old 1000-sample bound written for the wideband chirp (10 samples/Hz).
    auto narrow_chirp = evaluatePingFrame(
        busy_band.data(), busy_band.size(),
        kPingTrainingSkipSamples, kPingRMSCheckSamples,
        0.19f, 1402.0f / (2.0f * 96.0f),
        false, false, false);
    CHECK(narrow_chirp.ping_by_chirp_lock,
          "a narrowband chirp at 7.3 Hz is a real chirp signature (1402-sample gap error)");
    auto edge = evaluatePingFrame(
        busy_band.data(), busy_band.size(),
        kPingTrainingSkipSamples, kPingRMSCheckSamples,
        0.19f, -kPingMaxChirpCfoHz,
        false, false, false);
    CHECK(edge.ping_by_chirp_lock, "exactly the acquisition range still counts");

    auto valid_frame = evaluatePingFrame(
        busy_band.data(), busy_band.size(),
        kPingTrainingSkipSamples, kPingRMSCheckSamples,
        0.19f, 14.5f,
        true, true, true);
    CHECK(!valid_frame.is_ping, "valid LDPC frame should not classify as ping");

    auto full_ldpc_failure = evaluatePingFrame(
        busy_band.data(), busy_band.size(),
        kPingTrainingSkipSamples, kPingRMSCheckSamples,
        0.19f, -14.5f,
        false, false, true);
    CHECK(!full_ldpc_failure.is_ping,
          "chirp-locked full-LDPC failure with data energy should stay a frame failure");
    CHECK(!full_ldpc_failure.ping_by_silence,
          "busy-band full-LDPC failure should not rely on RMS silence");
    CHECK(!full_ldpc_failure.ping_by_chirp_lock,
          "busy-band full-LDPC failure must not emit a false PING");

    auto low_snr_ping_after_llr_reject = evaluatePingFrame(
        busy_band.data(), busy_band.size(),
        kPingTrainingSkipSamples, kPingRMSCheckSamples,
        0.908f, 0.0f,
        false, false, false);
    CHECK(low_snr_ping_after_llr_reject.is_ping,
          "measured SNR15 chirp lock plus rejected data frame should classify as ping");
    CHECK(low_snr_ping_after_llr_reject.ping_by_chirp_lock,
          "measured SNR15 fallback should depend on chirp lock");
}

// A silent PING gap through an UNFILTERED receive path: broadband noise lifts the raw gap/training
// ratio over the threshold (0.58-0.95 measured on the wideband GUI at 20 dB), while in the signal band
// the gap reads 1/sqrt(1 + SNR). The in-band ratio proves silence; a payload at the training's level
// does not pass either way.
void test_ping_silence_in_band() {
    std::vector<float> flooded(kPingTrainingSkipSamples + kPingRMSCheckSamples, 0.0f);
    for (size_t i = 0; i < kPingTrainingSkipSamples; ++i) flooded[i] = 1.0f;
    for (size_t i = kPingTrainingSkipSamples; i < flooded.size(); ++i) flooded[i] = 0.6f;  // raw 0.6
    auto ping = evaluatePingFrame(flooded.data(), flooded.size(), kPingTrainingSkipSamples,
                                  kPingRMSCheckSamples, 0.97f, 0.0f, false, true, false,
                                  /*gap_noise=*/PingGapNoise{}, /*data_inband_rms=*/0.1f,
                                  /*training_inband_rms=*/1.0f);
    CHECK(ping.ratio > kPingMaxDataToTrainingRMSRatio, "the raw ratio reads the flooded gap as busy");
    CHECK(ping.ping_by_silence, "the in-band ratio proves the gap silent (20 dB: ~0.1)");
    auto payload = evaluatePingFrame(flooded.data(), flooded.size(), kPingTrainingSkipSamples,
                                     kPingRMSCheckSamples, 0.97f, 0.0f, false, true, false,
                                     PingGapNoise{}, /*data_inband_rms=*/0.95f,
                                     /*training_inband_rms=*/1.0f);
    CHECK(!payload.ping_by_silence, "a payload at the training's level is not silence in the band");
    auto unmeasured = evaluatePingFrame(flooded.data(), flooded.size(), kPingTrainingSkipSamples,
                                        kPingRMSCheckSamples, 0.97f, 0.0f, false, true, false);
    CHECK(!unmeasured.ping_by_silence, "without an in-band reading the raw ratio decides as before");
}

// BUG-PING-CLASSIFIER-CRASH: the silence ratio compares the spans' median 5 ms levels. On whole-span RMS
// a crash in a CONNECT's TRAINING read its payload as a silent window (a PING keyed over the CONNECT,
// 80 m QRN bed after a PONG), and a crash in a PING's window hid its silence.
void test_silence_ratio_crash_robust() {
    const size_t n = kPingTrainingSkipSamples + kPingRMSCheckSamples;
    std::vector<float> connect(n);
    for (size_t i = 0; i < n; ++i) connect[i] = (i % 2 == 0) ? 0.2f : -0.2f;
    for (size_t i = 1000; i < 1960; ++i) connect[i] *= 10.0f;  // a 20 ms crash in the training
    auto c = evaluatePingFrame(connect.data(), connect.size(), kPingTrainingSkipSamples,
                               kPingRMSCheckSamples, 0.5f, 7.3f, false, false, false);
    CHECK(rms(connect.data(), kPingTrainingSkipSamples) > 2.0f * rms(connect.data() + kPingTrainingSkipSamples,
                                                                       kPingRMSCheckSamples),
          "the crash doubles the training's RMS (a whole-span ratio would read the window silent)");
    CHECK_CLOSE(c.ratio, 1.0f, 0.01f, "the median levels read the payload at the training's level");
    CHECK(!c.ping_by_silence, "a payload behind a crashed training is not a silent window");

    std::vector<float> ping(n);
    for (size_t i = 0; i < n; ++i) ping[i] = ((i % 2 == 0) ? 1.0f : -1.0f) *
                                             (i < kPingTrainingSkipSamples ? 0.2f : 0.02f);
    for (size_t i = kPingTrainingSkipSamples + 500; i < kPingTrainingSkipSamples + 1460; ++i) {
        ping[i] *= 30.0f;  // a 20 ms crash in the window
    }
    auto p = evaluatePingFrame(ping.data(), ping.size(), kPingTrainingSkipSamples,
                               kPingRMSCheckSamples, 0.5f, 7.3f, false, false, false);
    CHECK(p.ping_by_silence, "a crash in a PING's window does not hide its silence");

    // Where the spectral reading exists it must agree: a noise swell over the training span (its level
    // is not a training's: nothing shows on the carriers) is no training, and a window holding a
    // payload's concentration is not silent.
    PingGapNoise swell;
    swell.spectral = true;
    swell.training_visible = false;
    auto s = evaluatePingFrame(ping.data(), ping.size(), kPingTrainingSkipSamples,
                               kPingRMSCheckSamples, 0.5f, 7.3f, false, false, false, swell);
    CHECK(!s.ping_by_silence, "a louder training span that is not a training proves no silence");
    PingGapNoise payload;
    payload.spectral = true;
    payload.training_visible = true;
    payload.concentrated = true;
    auto q = evaluatePingFrame(ping.data(), ping.size(), kPingTrainingSkipSamples,
                               kPingRMSCheckSamples, 0.5f, 7.3f, false, false, false, payload);
    CHECK(!q.ping_by_silence, "a window showing a payload's concentration is not silent");
    PingGapNoise agrees;
    agrees.spectral = true;
    agrees.training_visible = true;
    auto a = evaluatePingFrame(ping.data(), ping.size(), kPingTrainingSkipSamples,
                               kPingRMSCheckSamples, 0.5f, 7.3f, false, false, false, agrees);
    CHECK(a.ping_by_silence, "a visible training and an empty window: silent");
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


// ── BUG-SYNC-CURSOR-AHEAD: an unwritten slice must never classify as a PING ────
// Reproduces a rig failure: the sync cursor ran past the write head, the decoder sliced ring
// memory that reset() had zero-filled, and the classifier read the resulting digital silence
// as the STRONGEST POSSIBLE ping evidence:
//
//   [PI5] PING detected: path1=1 path2=0 ratio=0.000 chirp_corr=0.837 ldpc_ok=skipped
//
// That fabricated frame then set a search floor that walled off the genuine CONNECT_ACK
// for 2.5 s, and the connection deadlocked for 420 s.
//
// A live receiver cannot produce ~0.0 RMS (even a disconnected input carries dither): digital
// silence in the TRAINING window can only mean unwritten memory. kMinTrainingRMSForPingRatio is
// one 24-bit converter step, not a level (INV-RX-LEVEL-001): a PING heard 60 dB under the
// transmit level is still a PING.
void test_unwritten_slice_is_not_a_ping() {
    const size_t n = kPingTrainingSkipSamples + kPingRMSCheckSamples;
    std::vector<float> zeros(n, 0.0f);

    // The rig's exact conditions: real chirp lock, no LDPC attempt, zero-filled slice.
    auto d = evaluatePingFrame(zeros.data(), zeros.size(),
                               kPingTrainingSkipSamples, kPingRMSCheckSamples,
                               /*chirp_corr=*/0.837f, /*chirp_cfo_hz=*/-2.7f,
                               /*ldpc_decode_succeeded=*/false, /*ldpc_magic_valid=*/false,
                               /*ldpc_decode_attempted=*/false);
    CHECK(d.buffer_invalid, "a zero-filled training window must be flagged invalid");
    CHECK(!d.ping_by_silence, "an invalid buffer must not satisfy ping-by-silence");
    CHECK(!d.ping_by_chirp_lock,
          "an invalid buffer must not satisfy ping-by-chirp-lock either — the chirp was "
          "real (0.837) and zero data_rms trivially clears the silence ratio, so "
          "suppressing only the silence path would leave this route open");
    CHECK(!d.is_ping, "an unwritten slice must yield NO ping verdict");

    // A GENUINE ping at the measured live noise floor must still be detected. This is the
    // regression guard for the low-SNR PING path (#70): the reject keys on TRAINING rms
    // (physically impossible near zero), never on data_rms (a real silent gap reads ~0).
    std::vector<float> real(n, 0.0f);
    for (size_t i = 0; i < kPingTrainingSkipSamples; ++i) {
        real[i] = (i % 2 == 0) ? 0.05f : -0.05f;   // training present, well above the floor
    }
    for (size_t i = kPingTrainingSkipSamples; i < n; ++i) {
        real[i] = (i % 2 == 0) ? 0.010f : -0.010f; // payload area = ambient noise floor
    }
    auto g = evaluatePingFrame(real.data(), real.size(),
                               kPingTrainingSkipSamples, kPingRMSCheckSamples,
                               /*chirp_corr=*/0.837f, /*chirp_cfo_hz=*/-2.7f,
                               false, false, false);
    CHECK(!g.buffer_invalid, "a real training window is not flagged invalid");
    CHECK(g.is_ping, "a genuine low-level PING must still be detected");

    // The same PING 60 dB quieter (a quiet sound-card input): not unwritten memory, still a PING.
    std::vector<float> quiet(real);
    for (float& v : quiet) v *= 1e-3f;
    auto q = evaluatePingFrame(quiet.data(), quiet.size(),
                               kPingTrainingSkipSamples, kPingRMSCheckSamples,
                               /*chirp_corr=*/0.837f, /*chirp_cfo_hz=*/-2.7f,
                               false, false, false);
    CHECK(!q.buffer_invalid, "a PING 60 dB under the transmit level is a live signal");
    CHECK(q.is_ping, "and is still detected");

    // Boundary: exactly at the threshold counts as invalid (<=), just above does not.
    std::vector<float> at(n, kMinTrainingRMSForPingRatio);
    auto a = evaluatePingFrame(at.data(), at.size(), kPingTrainingSkipSamples,
                               kPingRMSCheckSamples, 0.837f, -2.7f, false, false, false);
    CHECK(a.buffer_invalid, "training rms exactly at the floor is invalid");
    std::vector<float> above(n, kMinTrainingRMSForPingRatio * 4.0f);
    auto b = evaluatePingFrame(above.data(), above.size(), kPingTrainingSkipSamples,
                               kPingRMSCheckSamples, 0.837f, -2.7f, false, false, false);
    CHECK(!b.buffer_invalid, "training rms above the floor is valid");
}

// ── BUG-PONG-JAMS-WEAK-CONNECT: a noise-level gap proves "no payload" only where one would show ──
// GUI, realistic radio at about -4.5 dB in-band: after one failed CONNECT the idle responder read every
// retry's payload as noise (in-band 0.188 against a 0.179 reference, inside the 1.5x gate), called it a
// PING about 3.4 s into the 4.8 s frame and keyed its PONG over the rest - a half-duplex radio is deaf
// while keyed, so all nine retries were destroyed by the responder itself. Before the frame could have
// ended, only a gap that is silent, or noise where a payload would have stood out, may skip the decode.
// The noise arm's verdict itself (the window's spectrum against the frame's silence) is
// ping_gap_spectral's, tested on real frames in PingGapSpectral; here the policy on top of it.
void test_weak_connect_is_not_a_ping_before_decode() {
    const size_t n = kPingTrainingSkipSamples + kPingRMSCheckSamples;
    // Raw samples: the payload region carries as much energy as the training (data/training ~1).
    std::vector<float> frame(n);
    for (size_t i = 0; i < n; ++i) frame[i] = (i % 2 == 0) ? 0.2f : -0.2f;
    // A weak CONNECT: its first symbols read as noise, and its training is too weak to have shown
    // a payload at its level.
    PingGapNoise weak;
    weak.measured = true;
    weak.gap_is_noise = true;
    weak.gap_is_noise_first_contact = true;  // the bare noise quantile holds, so this one does too
    weak.informative = false;
    auto weak_connect = evaluatePingFrame(
        frame.data(), frame.size(), kPingTrainingSkipSamples, kPingRMSCheckSamples,
        /*chirp_corr=*/0.50f, /*chirp_cfo_hz=*/7.3f, false, false, /*ldpc_attempted=*/true, weak);
    CHECK(!weak_connect.ping_by_silence, "a payload-bearing gap is not ratiometrically silent");
    CHECK(weak_connect.gap_is_noise, "a few symbols of a weak payload read as noise");
    CHECK(!weak_connect.gap_test_informative, "a training this weak cannot tell a payload from noise");
    CHECK(!payloadAbsenceProvenBeforeDecode(weak_connect),
          "so it proves nothing while the frame may still be arriving: decode the full frame first");
    CHECK(weak_connect.is_ping,
          "after the full decode failed the frame is over, and PATH2 may still call it a PING");
    // An initiator sends CONNECT only after a PONG: before this receiver has PONGed (first contact)
    // the weak frame cannot be a CONNECT, and the noise-level gap is enough for the immediate PONG.
    CHECK(pingVerdictBeforeDecodeAllowed(weak_connect, /*connect_plausible=*/false),
          "first contact: no CONNECT can be on the air, the PING is answered at once");
    CHECK(!pingVerdictBeforeDecodeAllowed(weak_connect, /*connect_plausible=*/true),
          "after a PONG the same frame may be the CONNECT: decode it first");

    // A genuine PING under a strong training: its gap really is empty, so it is answered at once.
    PingGapNoise empty_strong = weak;
    empty_strong.informative = true;
    auto ping = evaluatePingFrame(frame.data(), frame.size(), kPingTrainingSkipSamples,
                                  kPingRMSCheckSamples, 0.50f, 7.3f, false, false, true,
                                  empty_strong);
    CHECK(ping.gap_is_noise && ping.gap_test_informative, "strong training, empty gap: informative");
    CHECK(payloadAbsenceProvenBeforeDecode(ping), "a payload would have shown, so the PING stands");
    CHECK(pingVerdictBeforeDecodeAllowed(ping, /*connect_plausible=*/true),
          "even while a CONNECT is expected");

    // A payload seen in the window: no noise verdict at any stage.
    // BUG-PING-FIRST-CONTACT-NOISE-QUANTILE: a window over the bare noise quantile but far under what
    // a payload at the frame's own level reads (gap_is_noise false, gap_is_noise_first_contact true).
    PingGapNoise quantile_noise = empty_strong;
    quantile_noise.gap_is_noise = false;
    quantile_noise.gap_is_noise_first_contact = true;
    auto first_contact = evaluatePingFrame(frame.data(), frame.size(), kPingTrainingSkipSamples,
                                           kPingRMSCheckSamples, 0.50f, 7.3f, false, false, true,
                                           quantile_noise);
    CHECK(!first_contact.gap_is_noise && first_contact.gap_is_noise_first_contact,
          "the first-contact reading is carried apart from the bare one");
    CHECK(pingVerdictBeforeDecodeAllowed(first_contact, /*connect_plausible=*/false),
          "first contact: a window no payload of this frame would read is a PING");
    CHECK(!payloadAbsenceProvenBeforeDecode(first_contact) &&
              !pingVerdictBeforeDecodeAllowed(first_contact, /*connect_plausible=*/true),
          "after a PONG it proves nothing: the CONNECT may have faded under its training");

    PingGapNoise payload = empty_strong;
    payload.gap_is_noise = false;
    payload.gap_is_noise_first_contact = false;
    auto frame_seen = evaluatePingFrame(frame.data(), frame.size(), kPingTrainingSkipSamples,
                                        kPingRMSCheckSamples, 0.50f, 7.3f, false, false, true,
                                        payload);
    CHECK(!frame_seen.gap_is_noise && !frame_seen.is_ping,
          "a window holding a payload is a frame, after the decode as before it");
    CHECK(!pingVerdictBeforeDecodeAllowed(frame_seen, /*connect_plausible=*/false),
          "even on first contact");

    // No measurement (arm disabled, e.g. while CONNECTING, or the frame's silence unread): nothing
    // is informative and the silence ratio alone decides, as before. A verdict struct that says
    // "noise" without having measured counts for nothing.
    PingGapNoise unmeasured = empty_strong;
    unmeasured.measured = false;
    auto no_ref = evaluatePingFrame(frame.data(), frame.size(), kPingTrainingSkipSamples,
                                    kPingRMSCheckSamples, 0.50f, 7.3f, false, false, true,
                                    unmeasured);
    CHECK(!no_ref.gap_is_noise && !no_ref.gap_test_informative, "no reference, no noise verdict");
    CHECK(!payloadAbsenceProvenBeforeDecode(no_ref), "and nothing is proven before the decode");
}

int main() {
    test_rms_and_ping_detection();
    test_ping_chirp_lock_fallback();
    test_ping_silence_in_band();
    test_silence_ratio_crash_robust();
    test_false_lock_advance();
    test_control_first_peek_policy();
    test_sync_recovery_gate();
    test_burst_descriptor_anchor_flags_match_current_group();
    test_non_data_frame_detection();
    test_consumed_samples_policy();
    test_provisional_burst_air_gate_policy();
    test_physical_burst_end_wire_policy();
    test_unwritten_slice_is_not_a_ping();
    test_weak_connect_is_not_a_ping_before_decode();

    if (tests_failed != 0) {
        std::cout << "StreamingFramePolicy: " << (tests_run - tests_failed)
                  << "/" << tests_run << " passed\n";
        return 1;
    }

    std::cout << "StreamingFramePolicy: " << tests_run << "/" << tests_run << " passed\n";
    return 0;
}
