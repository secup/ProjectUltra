#include "gui/modem/streaming_decoder.hpp"
#include "gui/modem/streaming_encoder.hpp"
#include "ota_channel_core/channel.hpp"
#include "ultra/logging.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "waveform/ofdm_chirp_waveform.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

using namespace ultra;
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

ModemConfig makeOFDMConfig(Modulation mod, CodeRate rate) {
    ModemConfig cfg;
    cfg.fft_size = 1024;
    cfg.num_carriers = 59;
    cfg.sample_rate = 48000;
    cfg.center_freq = 1500.0f;
    cfg.cp_mode = CyclicPrefixMode::LONG;
    cfg.modulation = mod;
    cfg.code_rate = rate;
    cfg.use_pilots = true;
    cfg.pilot_spacing = 10;
    return cfg;
}

void checkMatchingOFDMGeometry(Modulation mod,
                               CodeRate rate,
                               int expected_spacing,
                               int expected_data_carriers,
                               int expected_bits_per_symbol) {
    auto cfg = makeOFDMConfig(mod, rate);

    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(cfg);
    encoder.setDataMode(mod, rate);

    StreamingDecoder decoder;
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, cfg, mod, rate);
    decoder.applyPendingConfigForTesting();  // §14.36: connected-OFDM apply is deferred to processBuffer

    auto tx = encoder.getConfig();
    auto rx = decoder.getConfig();

    CHECK(tx.mode == protocol::WaveformMode::OFDM_CHIRP, "encoder should report OFDM_CHIRP mode");
    CHECK(rx.mode == protocol::WaveformMode::OFDM_CHIRP, "decoder should report OFDM_CHIRP mode");
    CHECK(tx.modulation == mod && rx.modulation == mod, "TX/RX modulation should match requested mode");
    CHECK(tx.code_rate == rate && rx.code_rate == rate, "TX/RX code rate should match requested mode");
    CHECK(tx.num_carriers == 59 && rx.num_carriers == 59, "TX/RX total carrier count should match");
    CHECK(tx.pilot_spacing == expected_spacing, "encoder pilot spacing should follow waveform policy");
    CHECK(rx.pilot_spacing == expected_spacing, "decoder pilot spacing should follow waveform policy");
    CHECK(tx.data_carriers == expected_data_carriers, "encoder data carriers should match pilot geometry");
    CHECK(rx.data_carriers == expected_data_carriers, "decoder data carriers should match pilot geometry");
    CHECK(tx.bits_per_symbol == expected_bits_per_symbol, "encoder bits/symbol should match geometry");
    CHECK(rx.bits_per_symbol == expected_bits_per_symbol, "decoder bits/symbol should match geometry");
}

// NOTE: the OFDM band is coherent-only (differential DQPSK/D8PSK retired from OFDM
// and relocated to MC-DPSK — see OFDM_COHERENT_ONLY_DECISION). The waveform now
// applies coherent pilot geometry to every OFDM mode, so the old differential-OFDM
// geometry expectations (spacing 10/15/8) no longer describe a live path. The
// coherent cases below validate the geometry helper on the modes the ladder selects.
void test_coherent_ofdm_config_match() {
    // FIXED-GRID BAND: R1/2 rides the sp8 grid -> 8 pilots, 51 data.
    checkMatchingOFDMGeometry(Modulation::QPSK, CodeRate::R1_2, 8, 51, 102);
    checkMatchingOFDMGeometry(Modulation::QPSK, CodeRate::R3_4, 8, 51, 102);
}

void test_burst_group_clamps_match() {
    StreamingEncoder encoder;
    StreamingDecoder decoder;

    encoder.setBurstGroupSize(1);
    decoder.setBurstGroupSize(1);
    CHECK(encoder.getBurstGroupSize() == 2, "encoder burst group should clamp low values");
    CHECK(decoder.getBurstGroupSize() == 2, "decoder burst group should clamp low values");

    encoder.setBurstGroupSize(99);
    decoder.setBurstGroupSize(99);
    // Ceiling 32: deep burst groups span multiple
    // coherence times for file-class fade diversity (see sanitizeBurstGroupSize).
    CHECK(encoder.getBurstGroupSize() == 32, "encoder burst group should clamp high values");
    CHECK(decoder.getBurstGroupSize() == 32, "decoder burst group should clamp high values");

    encoder.setBurstGroupSize(6);
    decoder.setBurstGroupSize(6);
    CHECK(encoder.getBurstGroupSize() == 6, "encoder burst group should preserve valid values");
    CHECK(decoder.getBurstGroupSize() == 6, "decoder burst group should preserve valid values");
}

void test_decoder_buffer_capacity_policy() {
    StreamingDecoder default_decoder;
    CHECK(default_decoder.bufferCapacitySamples() == StreamingDecoder::kDefaultBufferSamples,
          "default decoder ring capacity should preserve historical size");

    constexpr size_t smaller_real_radio_ring = 144000;  // 3 seconds at 48 kHz
    StreamingDecoder compact_decoder(smaller_real_radio_ring);
    CHECK(compact_decoder.bufferCapacitySamples() == smaller_real_radio_ring,
          "constructor should preserve caller-provided valid ring capacity");
    std::vector<float> compact_samples(smaller_real_radio_ring + 8, 0.001f);
    compact_decoder.feedAudio(compact_samples.data(), compact_samples.size());
    CHECK(compact_decoder.samplesInBuffer() == smaller_real_radio_ring,
          "custom ring should wrap at the caller-provided capacity");

    bool rejected = false;
    try {
        StreamingDecoder invalid_decoder(StreamingDecoder::kMinimumBufferSamples - 1);
        (void)invalid_decoder;
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    CHECK(rejected, "decoder should reject rings smaller than the sync search window");
}

void test_forced_full_preamble_is_one_shot() {
    auto cfg = makeOFDMConfig(Modulation::DQPSK, CodeRate::R1_4);

    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(cfg);
    encoder.setDataMode(Modulation::DQPSK, CodeRate::R1_4);

    Bytes frame = protocol::v2::ControlFrame::makeAck("BRAVO", "ALPHA", 7).serialize();
    auto light = encoder.encodeFrameLight(frame);

    encoder.forceNextFrameFullPreamble();
    auto forced_full = encoder.encodeFrameLight(frame);
    auto light_again = encoder.encodeFrameLight(frame);

    CHECK(!light.empty(), "light OFDM encode should produce samples");
    CHECK(forced_full.size() > light.size(), "forced anchor should use a longer full preamble");
    CHECK(forced_full.size() - light.size() >= 20000,
          "forced anchor should include the OFDM chirp, not just LTS");
    CHECK(light_again.size() == light.size(), "forced full preamble should be one-shot");
}

void test_multi_frame_ofdm_burst_starts_with_full_anchor() {
    auto cfg = makeOFDMConfig(Modulation::DQPSK, CodeRate::R1_4);

    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(cfg);
    encoder.setDataMode(Modulation::DQPSK, CodeRate::R1_4);

    auto data = protocol::v2::makeFixedDataFrame(
        "ALPHA", "BRAVO", 8, Bytes(16, 0x42), CodeRate::R1_4).serialize();

    const auto full = encoder.encodeFrame(data);
    const auto light = encoder.encodeFrameLight(data);
    const auto burst = encoder.encodeBurstLight({data, data, data});
    const auto light_after_burst = encoder.encodeFrameLight(data);

    CHECK(!full.empty(), "full OFDM encode should produce samples");
    CHECK(!light.empty(), "light OFDM encode should produce samples");
    CHECK(full.size() > light.size(), "full OFDM preamble should be longer than data preamble");
    CHECK(burst.size() == full.size() + 2 * light.size(),
          "3-frame OFDM burst should use full anchor then light preambles");
    CHECK(light_after_burst.size() == light.size(),
          "multi-frame burst anchor should not leave one-shot full preamble armed");
}

void test_single_frame_ofdm_burst_uses_full_anchor() {
    auto cfg = makeOFDMConfig(Modulation::QAM16, CodeRate::R1_2);

    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(cfg);
    encoder.setDataMode(Modulation::QAM16, CodeRate::R1_2);

    auto data = protocol::v2::makeFixedDataFrame(
        "BRAVO", "ALPHA", 8, Bytes(24, 0x42), CodeRate::R1_2).serialize();

    const auto light = encoder.encodeFrameLight(data);
    const auto burst = encoder.encodeBurstLight({data});
    const auto light_after_burst = encoder.encodeFrameLight(data);

    CHECK(!light.empty(), "light OFDM encode should produce samples");
    CHECK(burst.size() > light.size(),
          "single-frame OFDM DATA burst should use full anchor after idle");
    CHECK(burst.size() - light.size() >= 20000,
          "single-frame OFDM DATA burst should include chirp+LTS anchor");
    CHECK(light_after_burst.size() == light.size(),
          "single-frame burst anchor should not leave one-shot full preamble armed");
}

void test_connected_ofdm_config_arms_full_anchor() {
    auto cfg = makeOFDMConfig(Modulation::DQPSK, CodeRate::R1_4);

    StreamingDecoder decoder;
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                                 cfg, Modulation::DQPSK, CodeRate::R1_4);
    decoder.applyPendingConfigForTesting();  // §14.36: deferred to processBuffer
    CHECK(decoder.expectsFullOFDMAnchorForTesting(),
          "connected OFDM entry should arm full chirp+LTS acquisition");

    decoder.expectFullOFDMAnchorOnce();
    auto promoted = makeOFDMConfig(Modulation::QAM16, CodeRate::R1_2);
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                                 promoted, Modulation::QAM16, CodeRate::R1_2);
    decoder.applyPendingConfigForTesting();  // §14.36: deferred to processBuffer
    CHECK(decoder.expectsFullOFDMAnchorForTesting(),
          "connected OFDM reconfiguration must not clear a pending full-anchor expectation");

    decoder.clearFullOFDMAnchorExpectation();
    CHECK(!decoder.expectsFullOFDMAnchorForTesting(),
          "local DATA TX should be able to clear a pending peer-DATA full-anchor expectation");
}

void test_burst_header_current_anchor_controls_receiver_search() {
    struct DescriptorOutcome {
        bool descriptor_matches = false;
        bool expects_full_anchor = false;
        bool warm_cfo_certified = false;
        bool poisoned_before_decode = false;
        float final_cfo_hz = 0.0f;
    };
    auto run = [](bool announce_full) {
        constexpr Modulation kMod = Modulation::QPSK;
        constexpr CodeRate kRate = CodeRate::R3_4;
        const auto cfg = makeOFDMConfig(kMod, kRate);

        uint8_t flags = 0;
        if (announce_full) {
            flags |= protocol::v2::ControlFrame::
                BURST_FLAG_CURRENT_GROUP_FULL_ANCHOR;
        }
        const auto descriptor = protocol::v2::ControlFrame::makeBurstHeader(
            "ALPHA", "BRAVO", /*seq=*/9, /*group_size=*/2,
            /*cw_per_frame=*/8, kMod, kRate, flags);

        StreamingEncoder encoder;
        encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
        encoder.setOFDMConfig(cfg);
        encoder.setDataMode(kMod, kRate);
        const auto tx = encoder.encodeFrame(descriptor.serialize());

        std::vector<float> audio(48000, 0.0f);
        audio.insert(audio.end(), tx.begin(), tx.end());
        audio.resize(audio.size() + 96000, 0.0f);

        StreamingDecoder decoder;
        decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                                     cfg, kMod, kRate);
        decoder.applyPendingConfigForTesting();
        constexpr size_t kChunk = 1200;
        bool poisoned_before_decode = false;
        for (size_t pos = 0; pos < audio.size() && !decoder.hasBurstDescriptor();
             pos += kChunk) {
            const size_t n = std::min(kChunk, audio.size() - pos);
            decoder.feedAudio(audio.data() + pos, n);
            decoder.processBuffer();
            if (!poisoned_before_decode &&
                decoder.stateForTesting() == DecoderState::SYNC_FOUND) {
                // Reproduce the live failure's lifecycle: a preceding crater left
                // a stale -0.70 Hz tracker value, while this valid descriptor's
                // own pilot-refined CFO is near zero. Certification without the
                // control-first feedback store would preserve the poison.
                decoder.setKnownCFO(-0.70f);
                poisoned_before_decode = true;
            }
        }
        const auto parsed = decoder.lastBurstDescriptor();
        return DescriptorOutcome{
            decoder.hasBurstDescriptor() &&
                parsed.current_group_full_anchor == announce_full,
            decoder.expectsFullOFDMAnchorForTesting(),
            decoder.warmCFOCertifiedForTesting(),
            poisoned_before_decode,
            decoder.getLastCFO()};
    };

    const auto light = run(/*announce_full=*/false);
    CHECK(light.descriptor_matches && !light.expects_full_anchor,
          "legacy/same-mode descriptor must retain the warm light-LTS handoff");
    CHECK(light.warm_cfo_certified,
          "valid light BURST_HEADER must certify the classic OFDM CFO before DATA");
    CHECK(light.poisoned_before_decode && std::abs(light.final_cfo_hz) < 0.25f,
          "light BURST_HEADER must replace stale -0.70 Hz CFO with its own near-zero estimate");

    const auto full = run(/*announce_full=*/true);
    CHECK(full.descriptor_matches && full.expects_full_anchor,
          "current-group FULL descriptor bit must arm full chirp+LTS acquisition");
    CHECK(full.warm_cfo_certified,
          "valid full BURST_HEADER must restore the CFO certificate before DATA");
    CHECK(full.poisoned_before_decode && std::abs(full.final_cfo_hz) < 0.25f,
          "full BURST_HEADER must replace stale -0.70 Hz CFO before DATA acquisition");
}

// BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION (INV-CFO-007): a 500 Hz session holding a CERTIFIED CFO
// hears a burst descriptor after the link's frequency moved. The descriptor fails at the certified
// CFO; its own LTS pair reads the step (lts_cfo::stepHypothesisHz), the frame is demodulated once
// more there, and only its CRC pass moves the session's CFO. AWGN 20 dB, the production 500 Hz
// geometry, one descriptor per fresh connected decoder (measure_ack_fer desc_light).
struct CfoStepOutcome {
    bool decoded = false;
    uint32_t redecodes = 0;
    uint32_t adopted = 0;
    float tracked_hz = 0.0f;
    float reference_hz = 0.0f;
    // The hypothesis ledger's OFDM CFO-step rows (INV-RX-HYPOTHESIS-001): their attempts are the
    // re-decodes, their CRC passes the adopted steps.
    uint64_t ledger_attempts = 0;
    uint64_t ledger_decoded = 0;
};

// The OFDM CFO-step families of a decoder's hypothesis ledger summed: {attempts, decoded}.
std::pair<uint64_t, uint64_t> ofdmCfoStepLedger(const StreamingDecoder& decoder) {
    const auto t = decoder.hypothesisTotals();
    std::pair<uint64_t, uint64_t> sum{0, 0};
    for (const Hypothesis h : {Hypothesis::ControlCfoStep, Hypothesis::FrameCfoStep,
                               Hypothesis::BurstMemberCfoStep}) {
        sum.first += t[static_cast<size_t>(h)].attempts;
        sum.second += t[static_cast<size_t>(h)].decoded;
    }
    return sum;
}

CfoStepOutcome runCertifiedCfoStepDescriptor(float channel_cfo_hz, float certified_cfo_hz,
                                             bool kill_payload, uint64_t seed) {
    constexpr Modulation kMod = Modulation::QPSK;
    constexpr CodeRate kRate = CodeRate::R2_3;
    constexpr int kCw = 8;
    ModemConfig cfg = presets::narrowbandOFDM();
    cfg.modulation = kMod;
    cfg.code_rate = kRate;
    cfg.pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(kMod, kRate);

    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_NARROW);
    encoder.setOFDMConfig(cfg);
    encoder.setDataMode(kMod, kRate);
    encoder.setFixedFrameCodewords(kCw);
    const auto desc = protocol::v2::ControlFrame::makeBurstHeader(
        protocol::v2::kBurstDescriptorIdentity, protocol::v2::kBurstDescriptorIdentity,
        /*seq=*/0, /*group_size=*/6, static_cast<uint8_t>(kCw), kMod, kRate,
        /*interleave_flags=*/0);
    std::vector<float> tx = encoder.encodeFrame(desc.serialize());
    if (kill_payload) {
        // The chirp and the LTS pair stay; the codeword's symbols (the frame's last ~1 s) are
        // silenced, so the frame fails its CRC at ANY CFO while its LTS still reads the CFO.
        const size_t keep = tx.size() > 40000 ? tx.size() - 40000 : 0;
        std::fill(tx.begin() + static_cast<std::ptrdiff_t>(keep), tx.end(), 0.0f);
    }

    StreamingDecoder decoder;
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_NARROW, cfg, kMod, kRate);
    decoder.setFixedFrameCodewords(kCw);
    decoder.applyPendingConfigForTesting();
    decoder.holdCertifiedCFOForTesting(certified_cfo_hz);
    decoder.expectFullOFDMAnchorOnce();
    decoder.announceChirpAnchorOnce();

    ota_channel_core::SimulatedChannel channel;
    channel.setSeed(seed);
    channel.configure(20.0f, ota_channel_core::ChannelType::AWGN);
    channel.setTxCFO(channel_cfo_hz);
    constexpr size_t kChunk = 4800;
    for (size_t fed = 0; fed < 9600; fed += kChunk) {  // band noise before the burst
        auto rx = channel.receiveForB(kChunk);
        decoder.feedAudio(rx.data(), rx.size());
        decoder.processBuffer();
    }
    channel.transmitFromA(tx);
    const size_t target = std::max(tx.size(), size_t(120000)) + 8 * kChunk;
    for (size_t fed = 0; fed < target && decoder.descriptorsConsumedForTesting() == 0;
         fed += kChunk) {
        auto rx = channel.receiveForB(kChunk);
        decoder.feedAudio(rx.data(), rx.size());
        decoder.processBuffer();
    }
    CfoStepOutcome out;
    out.decoded = decoder.descriptorsConsumedForTesting() > 0;
    out.redecodes = decoder.cfoStepRedecodesForTesting();
    out.adopted = decoder.cfoStepsAdoptedForTesting();
    out.tracked_hz = decoder.getLastCFO();
    out.reference_hz = decoder.sessionReferenceCFOForTesting();
    std::tie(out.ledger_attempts, out.ledger_decoded) = ofdmCfoStepLedger(decoder);
    return out;
}

// The ledger's own bookkeeping (INV-RX-HYPOTHESIS-001): an attempt is recorded when its scope ends,
// with its time; decoded implies accepted; a cancelled attempt leaves nothing; a family that accepts
// without a CRC is credited its decode separately.
void test_hypothesis_ledger_bookkeeping() {
    HypothesisLedger ledger;
    {
        HypothesisAttempt a(ledger, Hypothesis::MarkerTiming);
        a.accept();
    }
    {
        HypothesisAttempt a(ledger, Hypothesis::MarkerTiming);
        a.decodedIf(true);
    }
    { HypothesisAttempt a(ledger, Hypothesis::MarkerTiming); }
    {
        HypothesisAttempt a(ledger, Hypothesis::FrameCfoStep);
        a.cancel();
    }
    ledger.creditDecoded(Hypothesis::McOtherRung);
    const auto t = ledger.totals();
    const auto& ns = t[static_cast<size_t>(Hypothesis::MarkerTiming)];
    CHECK(ns.attempts == 3 && ns.accepted == 2 && ns.decoded == 1 && ns.max_micros <= ns.micros,
          "ledger: three attempts, two kept, one decoded, the worst time inside the total");
    CHECK(t[static_cast<size_t>(Hypothesis::FrameCfoStep)].attempts == 0,
          "ledger: a cancelled attempt is not recorded");
    CHECK(t[static_cast<size_t>(Hypothesis::McOtherRung)].decoded == 1 &&
              t[static_cast<size_t>(Hypothesis::McOtherRung)].attempts == 0,
          "ledger: a CRC credit adds a decode without an attempt");
    bool names_unique = true;
    for (size_t i = 0; i < kHypothesisCount; ++i) {
        for (size_t j = i + 1; j < kHypothesisCount; ++j) {
            if (std::string(hypothesisName(static_cast<Hypothesis>(i))) ==
                hypothesisName(static_cast<Hypothesis>(j))) {
                names_unique = false;
            }
        }
        if (std::string(hypothesisName(static_cast<Hypothesis>(i))) == "?") names_unique = false;
    }
    CHECK(names_unique, "ledger: every family has its own name (the replay report's keys)");
}

void test_certified_cfo_step_adopted_only_on_crc_pass() {
    for (uint64_t seed : {11ull, 23ull, 43ull}) {
        // A passing frame never asks for a second demodulation.
        const auto same = runCertifiedCfoStepDescriptor(7.3f, 7.3f, false, seed);
        CHECK(same.decoded && same.redecodes == 0 && same.adopted == 0 &&
                  std::abs(same.tracked_hz - 7.3f) < 0.3f,
              "certified CFO = the link's: the descriptor decodes, no CFO-step re-decode");

        // The link moved +4 Hz after the certificate (17 % of the 23.4 Hz carrier spacing): the
        // descriptor decodes at its own LTS reading and the step becomes the session's CFO.
        const auto step = runCertifiedCfoStepDescriptor(11.3f, 7.3f, false, seed);
        CHECK(step.decoded && step.redecodes == 1 && step.adopted == 1,
              "certified 7.3 Hz, link 11.3 Hz: one re-decode at the LTS reading, CRC pass, step adopted");
        CHECK(step.ledger_attempts == 1 && step.ledger_decoded == 1,
              "the hypothesis ledger counts that re-decode and its CRC pass");
        CHECK(std::abs(step.tracked_hz - 11.3f) < 0.3f && std::abs(step.reference_hz - 11.3f) < 0.3f,
              "the proven step is the tracked CFO and the session reference");

        // Same step, but the frame cannot decode at any CFO: the hypothesis is tried and NOT
        // adopted - the certified value stays. (The session reference may still move: the
        // anchor's own chirp votes in its median, INV-CFO-006 - that is the chirp's evidence.)
        const auto dead = runCertifiedCfoStepDescriptor(11.3f, 7.3f, true, seed);
        CHECK(!dead.decoded && dead.redecodes >= 1 && dead.adopted == 0 &&
                  std::abs(dead.tracked_hz - 7.3f) < 0.05f,
              "a step hypothesis whose re-decode fails its CRC never moves the certified CFO");
        CHECK(dead.ledger_attempts == dead.redecodes && dead.ledger_decoded == 0,
              "the ledger counts every failed step re-decode, and no win");

        // A failed frame whose reading the certified prior explains (0.7 Hz: inside the channel's
        // own Doppler allowance) never asks.
        const auto small = runCertifiedCfoStepDescriptor(8.0f, 7.3f, true, seed);
        CHECK(!small.decoded && small.redecodes == 0 && small.adopted == 0,
              "a failed frame with a reading inside the certified prior's explanation: no re-decode");
    }
}

// BUG-FAILED-FRAME-CFO-LATCH: a lone wideband DATA frame (QPSK R1/4, 4 codewords, full anchor) at
// AWGN 3 dB reaches a receiver holding 5.3 Hz on a 7.3 Hz link - the value a failed frame's pilot
// walk left on a TNC session (tsw22: 66 s of resends lost). A 2 Hz error fails the frame
// (measure_ack_fer data4_full, 60 frames: 3 decoded at a certified 5.3 Hz, 8 at an uncertified one,
// 57 at 7.3 Hz); its LTS pair (sigma ~1.3 Hz) does not read the error, its pilots' common-phase
// slope does (+2.0 +- 0.05 Hz over 28 symbols). The frame is demodulated once more there with the
// LTS stage held, and only the CRC pass moves the CFO (INV-CFO-007).
struct HeldCfoFrames {
    int decoded = 0;
    uint32_t redecodes = 0;
    uint32_t adopted = 0;
    int tracked_near_link = 0;
    uint64_t ledger_attempts = 0;  // the ledger's OFDM CFO-step rows (ofdmCfoStepLedger)
    uint64_t ledger_decoded = 0;
};

HeldCfoFrames runHeldCfoDataFrames(float link_cfo_hz, float held_cfo_hz, bool certified,
                                   int frames, uint64_t channel_seed = 29, float snr_db = 3.0f) {
    constexpr Modulation kMod = Modulation::QPSK;
    constexpr CodeRate kRate = CodeRate::R1_4;
    constexpr int kCw = 4;
    auto cfg = makeOFDMConfig(kMod, kRate);
    cfg.pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(kMod, kRate);
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(cfg);
    encoder.setDataMode(kMod, kRate);
    encoder.setFixedFrameCodewords(kCw);

    ota_channel_core::SimulatedChannel channel;
    channel.setSeed(channel_seed);
    channel.configure(snr_db, ota_channel_core::ChannelType::AWGN);
    channel.setTxCFO(link_cfo_hz);
    constexpr size_t kChunk = 4800;
    HeldCfoFrames out;
    for (int i = 0; i < frames; ++i) {
        const Bytes frame = protocol::v2::makeFixedDataFrame(
            "ALPHA", "BRAVO", static_cast<uint16_t>(100 + i),
            Bytes(20, static_cast<uint8_t>(0x40 + i)), kRate, kCw).serialize();
        const std::vector<float> tx = encoder.encodeFrame(frame);

        StreamingDecoder decoder;
        decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, cfg, kMod, kRate);
        decoder.setFixedFrameCodewords(kCw);
        decoder.applyPendingConfigForTesting();
        if (certified) {
            decoder.holdCertifiedCFOForTesting(held_cfo_hz);
        } else {
            decoder.setKnownCFO(held_cfo_hz);
        }
        decoder.expectFullOFDMAnchorOnce();
        for (size_t fed = 0; fed < 9600; fed += kChunk) {  // band noise before the frame
            auto rx = channel.receiveForB(kChunk);
            decoder.feedAudio(rx.data(), rx.size());
            decoder.processBuffer();
        }
        channel.transmitFromA(tx);
        bool got = false;
        const size_t target = tx.size() + 12 * kChunk;
        for (size_t fed = 0; fed < target && !got; fed += kChunk) {
            auto rx = channel.receiveForB(kChunk);
            decoder.feedAudio(rx.data(), rx.size());
            decoder.processBuffer();
            while (decoder.hasFrame()) {
                const auto r = decoder.getFrame();
                if (r.success && r.frame_data == frame) got = true;
            }
        }
        out.decoded += got ? 1 : 0;
        out.redecodes += decoder.cfoStepRedecodesForTesting();
        out.adopted += decoder.cfoStepsAdoptedForTesting();
        const auto ledger = ofdmCfoStepLedger(decoder);
        out.ledger_attempts += ledger.first;
        out.ledger_decoded += ledger.second;
        if (std::abs(decoder.getLastCFO() - link_cfo_hz) < 0.5f) ++out.tracked_near_link;
    }
    return out;
}

void test_failed_frame_retried_at_its_pilot_cfo_reading() {
    constexpr int kFrames = 12;
    const auto right = runHeldCfoDataFrames(7.3f, 7.3f, /*certified=*/true, kFrames);
    const auto cert = runHeldCfoDataFrames(7.3f, 5.3f, /*certified=*/true, kFrames);
    const auto uncert = runHeldCfoDataFrames(7.3f, 5.3f, /*certified=*/false, kFrames);
    std::cout << "  AWGN 3 dB lone frames decoded of " << kFrames << " (re-decodes, adopted): held 7.3 "
              << right.decoded << " (" << right.redecodes << ", " << right.adopted
              << "), held 5.3 certified " << cert.decoded << " (" << cert.redecodes << ", "
              << cert.adopted << ", " << cert.tracked_near_link << " left at the link)"
              << ", held 5.3 uncertified " << uncert.decoded << " (" << uncert.redecodes << ", "
              << uncert.adopted << ", " << uncert.tracked_near_link << " left at the link)\n";
    // Before the pilot-slope hypothesis these frames decoded at the 5.3 Hz they ran at only: 0.6
    // (certified) and 1.6 (uncertified) of 12 expected from the 60-frame measurement, 7 of 12 since
    // (measure_ack_fer: 42 and 45 of 60). A frame whose hypothesis decodes leaves the tracker at the
    // link's CFO; the right CFO held never asks. That needs the hypothesis to be the frame's FINEST
    // reading (cfo_step::finest): a frame whose LTS pair also read a step (8.8-9.1 Hz, sigma ~1.3)
    // decoded there too, inside the CPE capture, and left the session 1.5-1.8 Hz off the link (5 of
    // 40 channel seeds on macOS; the Linux CI's realization, 2026-12-12,
    // BUG-CFO-STEP-COARSE-READING-ADOPTED).
    // Since 2026-12-12 (INV-CFO-FRAME-001) the frame's CW0 peek feeds the tracker its pilots' slope
    // before the escalation demodulates the whole frame: most frames now decode there, at the link,
    // and only the rest need the CFO-step hypothesis (seed 29: certified 9 decoded with 7 steps ->
    // 11 with 2; uncertified 9 with 4 -> 11 with 2). Either way the CRC proves it, and every decoded
    // frame leaves the tracker at the link.
    CHECK(right.decoded >= 10 && right.redecodes == 0, "the link's own CFO held: the frames decode");
    CHECK(cert.decoded >= 5 && cert.tracked_near_link >= cert.decoded,
          "a certified 5.3 Hz on a 7.3 Hz link: frames decode at their pilots' reading, which "
          "becomes the tracked CFO");
    CHECK(uncert.decoded >= 5 && uncert.tracked_near_link >= uncert.decoded,
          "an uncertified 5.3 Hz the LTS pair cannot correct: the same");
    // BUG-CFO-STEP-COARSE-READING-ADOPTED: on this channel realization two frames' LTS pairs read a
    // step to 8.8 Hz and the frames decoded there, so the pair's reading became the session's CFO
    // 1.5 Hz off the link. The finest reading (cfo_step::finest) is the pilots' slope: every proven
    // step lands at the link.
    const auto cert13 = runHeldCfoDataFrames(7.3f, 5.3f, /*certified=*/true, kFrames, 13);
    std::cout << "  channel seed 13, held 5.3 certified: " << cert13.decoded << " decoded ("
              << cert13.redecodes << ", " << cert13.adopted << ", " << cert13.tracked_near_link
              << " left at the link)\n";
    CHECK(cert13.decoded >= 5 && cert13.tracked_near_link >= cert13.decoded,
          "a step proven where the LTS pair also read one is taken at the pilots' finer reading");
    CHECK(cert.ledger_attempts == cert.redecodes && cert.ledger_decoded == cert.adopted &&
              uncert.ledger_attempts == uncert.redecodes && uncert.ledger_decoded == uncert.adopted,
          "the hypothesis ledger's CFO-step rows: every re-decode an attempt, every adopted step a "
          "decoded frame (INV-RX-HYPOTHESIS-001)");
}

// B5 (ARCHITECTURE_PLAN): an UNCERTIFIED prior 4 Hz off the link (a revoke to the handshake's
// dual-chirp CFO, whose multipath phantom reaches 4.9 Hz wideband). The frame's LTS pair reads the
// error (significant, inside the phantom support) and its demodulation corrects all of it; the frame
// decodes there. The tracker must take what the frame decoded at: until 2026-12-12 the pilot ingest
// clamped every connected frame's move to 2 Hz (kMaxPilotCFODriftHz), so a lone frame left the
// session 2 Hz off - the value a delivered group then certifies, and a certified prior is never
// corrected again.
void test_uncertified_lts_correction_reaches_the_tracker() {
    constexpr int kFrames = 6;
    for (const float held : {3.3f, 11.3f}) {
        const auto r = runHeldCfoDataFrames(7.3f, held, /*certified=*/false, kFrames, 29, 10.0f);
        std::cout << "  AWGN 10 dB, uncertified " << held << " Hz on a 7.3 Hz link: " << r.decoded
                  << " of " << kFrames << " decoded, " << r.tracked_near_link
                  << " left the tracker at the link (re-decodes " << r.redecodes << ")\n";
        CHECK(r.decoded == kFrames, "a 4 Hz uncertified error is corrected by the frame's own LTS pair");
        CHECK(r.tracked_near_link == kFrames,
              "the tracker takes the CFO the frame decoded at, not 2 Hz of it");
    }
}

// BUG-FAILED-FRAME-CFO-LATCH: a lone OFDM frame that fails its CRC leaves the CFO tracker as it
// found it. The receiver holds 9.7 Hz (uncertified) on a 7.3 Hz link at AWGN 20 dB, so the frame's
// LTS pair reads the 2.4 Hz and its pilots walk the tracker toward 7.3 Hz. A frame whose second
// data half is another frame's (same preamble and LTS, confident wrong bits) fails its CRC: its
// walk must be undone, while the intact frame's CRC pass keeps it. Before the fix a failed frame's
// walk stayed and became the next frame's prior (TNC AWGN 3 dB: one 3.5-sigma LTS pair walked a
// correct 7.30 Hz to 5.30 Hz and seven resends failed there).
float trackedAfterLoneFrame(const std::vector<float>& tx, float link_cfo_hz, float held_cfo_hz,
                            const Bytes& expected, bool& decoded,
                            std::optional<StreamingDecoder::RungProfile> commanded = std::nullopt,
                            uint32_t* rung_fallbacks = nullptr) {
    constexpr Modulation kMod = Modulation::QPSK;
    constexpr CodeRate kRate = CodeRate::R1_4;
    auto cfg = makeOFDMConfig(kMod, kRate);
    cfg.pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(kMod, kRate);
    StreamingDecoder decoder;
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, cfg, kMod, kRate);
    decoder.setFixedFrameCodewords(4);
    decoder.applyPendingConfigForTesting();
    decoder.setKnownCFO(held_cfo_hz);
    decoder.setCommandedRungPrior(commanded);
    decoder.expectFullOFDMAnchorOnce();
    ota_channel_core::SimulatedChannel channel;
    channel.setSeed(31);
    channel.configure(20.0f, ota_channel_core::ChannelType::AWGN);
    channel.setTxCFO(link_cfo_hz);
    constexpr size_t kChunk = 4800;
    for (size_t fed = 0; fed < 9600; fed += kChunk) {
        auto rx = channel.receiveForB(kChunk);
        decoder.feedAudio(rx.data(), rx.size());
        decoder.processBuffer();
    }
    channel.transmitFromA(tx);
    decoded = false;
    for (size_t fed = 0; fed < tx.size() + 12 * kChunk; fed += kChunk) {
        auto rx = channel.receiveForB(kChunk);
        decoder.feedAudio(rx.data(), rx.size());
        decoder.processBuffer();
        while (decoder.hasFrame()) {
            const auto r = decoder.getFrame();
            if (r.success && r.frame_data == expected) decoded = true;
        }
    }
    if (rung_fallbacks) *rung_fallbacks = decoder.rungFallbacksForTesting();
    return decoder.getLastCFO();
}

void test_failed_frame_leaves_cfo_tracker_as_found() {
    constexpr Modulation kMod = Modulation::QPSK;
    constexpr CodeRate kRate = CodeRate::R1_4;
    auto cfg = makeOFDMConfig(kMod, kRate);
    cfg.pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(kMod, kRate);
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(cfg);
    encoder.setDataMode(kMod, kRate);
    encoder.setFixedFrameCodewords(4);
    auto frameBytes = [&](uint16_t seq, uint8_t fill) {
        return protocol::v2::makeFixedDataFrame("ALPHA", "BRAVO", seq, Bytes(20, fill), kRate, 4)
            .serialize();
    };
    const Bytes a = frameBytes(200, 0x5A);
    const std::vector<float> tx_a = encoder.encodeFrame(a);
    const std::vector<float> tx_b = encoder.encodeFrame(frameBytes(201, 0xA5));
    CHECK(tx_a.size() == tx_b.size(), "two frames of one geometry have one length");
    size_t data_start = 0;
    while (data_start < tx_a.size() && tx_a[data_start] == tx_b[data_start]) ++data_start;
    CHECK(data_start > tx_a.size() / 2 && data_start < tx_a.size(),
          "the frames share their anchor and LTS, and differ in their data");
    std::vector<float> spliced = tx_a;
    const size_t cut = data_start + (tx_a.size() - data_start) / 2;
    std::copy(tx_b.begin() + static_cast<std::ptrdiff_t>(cut), tx_b.end(),
              spliced.begin() + static_cast<std::ptrdiff_t>(cut));

    constexpr float kLink = 7.3f;
    constexpr float kHeld = 9.7f;
    bool intact_ok = false;
    bool spliced_ok = false;
    const float after_pass = trackedAfterLoneFrame(tx_a, kLink, kHeld, a, intact_ok);
    const float after_fail = trackedAfterLoneFrame(spliced, kLink, kHeld, a, spliced_ok);
    std::cout << "  held 9.7 Hz on a 7.3 Hz link: intact frame " << (intact_ok ? "decoded" : "FAILED")
              << ", tracker " << after_pass << " Hz; spliced frame "
              << (spliced_ok ? "decoded" : "failed") << ", tracker " << after_fail << " Hz\n";
    CHECK(intact_ok && after_pass < kHeld - 1.0f,
          "a CRC pass keeps the frame's pilot walk toward the link's CFO");
    CHECK(!spliced_ok, "the spliced frame fails its CRC");
    CHECK(std::abs(after_fail - kHeld) < 0.01f,
          "a failed frame leaves the tracker at the value it found");

    // BUG-RUNG-TRIAL-CFO-WALK-KEPT: the same frames while the receiver's last ACK commanded a rung
    // on another pilot grid (QPSK R1/2 cw8, sp8; the frames are QPSK R1/4 cw4, sp5) and the sender
    // did not obey. Each frame is demodulated at the commanded rung first (its pilots do not feed
    // the tracker), fails there, and falls back to the rung in use, whose pilots then feed it. The
    // walk start was noted only when no trial held the feedback, so a frame that failed at both
    // rungs kept its fallback's walk.
    const StreamingDecoder::RungProfile commanded{Modulation::QPSK, CodeRate::R1_2, 8};
    bool trial_intact_ok = false;
    bool trial_spliced_ok = false;
    uint32_t fallbacks_intact = 0;
    uint32_t fallbacks_spliced = 0;
    const float trial_pass =
        trackedAfterLoneFrame(tx_a, kLink, kHeld, a, trial_intact_ok, commanded, &fallbacks_intact);
    const float trial_fail = trackedAfterLoneFrame(spliced, kLink, kHeld, a, trial_spliced_ok,
                                                   commanded, &fallbacks_spliced);
    std::cout << "  rung trial (commanded QPSK R1/2 cw8, not obeyed): intact frame "
              << (trial_intact_ok ? "decoded" : "FAILED") << ", tracker " << trial_pass
              << " Hz; spliced frame " << (trial_spliced_ok ? "decoded" : "failed") << ", tracker "
              << trial_fail << " Hz (fallbacks " << fallbacks_intact << ", " << fallbacks_spliced
              << ")\n";
    CHECK(fallbacks_intact == 1 && fallbacks_spliced == 1,
          "each frame fails at the commanded rung and falls back to the rung in use");
    CHECK(trial_intact_ok && trial_pass < kHeld - 1.0f,
          "the fallback's CRC pass keeps its pilot walk toward the link's CFO, as without a trial");
    CHECK(!trial_spliced_ok && std::abs(trial_fail - kHeld) < 0.01f,
          "a frame that failed at both rungs leaves the tracker at the value it found");
}

void test_per_request_full_anchor_matches_descriptor_and_phy() {
    constexpr Modulation kMod = Modulation::QPSK;
    constexpr CodeRate kRate = CodeRate::R3_4;
    constexpr int kGroup = 2;
    constexpr int kCw = 2;
    const auto cfg = makeOFDMConfig(kMod, kRate);
    const std::vector<Bytes> frames{
        protocol::v2::makeFixedDataFrame(
            "ALPHA", "BRAVO", 20, Bytes(24, 0x31), kRate, kCw).serialize(),
        protocol::v2::makeFixedDataFrame(
            "ALPHA", "BRAVO", 21, Bytes(24, 0x32), kRate, kCw).serialize()};

    auto configure = [&](StreamingEncoder& encoder) {
        encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
        encoder.setOFDMConfig(cfg);
        encoder.setDataMode(kMod, kRate);
        encoder.setFixedFrameCodewords(kCw);
        encoder.setBurstGroupSize(kGroup);
        encoder.setBurstDescriptorEnabled(true);
        encoder.setBurstDescriptorIdentity("ALPHA", "BRAVO");
        encoder.setBurstGroupSeq(12);
    };

    // Queue-order analogue: an older ordinary request is encoded first, then a
    // later repair, then another ordinary request. Only the middle call owns the
    // full-anchor option.
    StreamingEncoder request_encoder;
    configure(request_encoder);
    const auto normal = request_encoder.encodeBurstLight(frames);
    const auto descriptor_only_repair = request_encoder.encodeBurstLight(
        frames, BurstAnchorOptions{/*force_full_group_start=*/false,
                                   /*force_full_descriptor=*/true});
    const auto repair = request_encoder.encodeBurstLight(
        frames, BurstAnchorOptions{/*force_full_group_start=*/true});
    const auto next_normal = request_encoder.encodeBurstLight(frames);

    CHECK(!normal.empty() && !descriptor_only_repair.empty() && !repair.empty(),
          "normal and both repair descriptor bursts must encode");
    CHECK(descriptor_only_repair.size() == normal.size(),
          "descriptor-only repair must retain the normal light DATA-group geometry");
    CHECK(repair.size() > normal.size() &&
              repair.size() - normal.size() >= 20000,
          "per-request repair must emit a physical full chirp at the DATA group start");
    const size_t exact_group_chirp_samples =
        request_encoder.getWaveform()->generatePreamble().size() -
        2u * static_cast<size_t>(
                 request_encoder.getWaveform()->getSamplesPerSymbol());
    CHECK(repair.size() - descriptor_only_repair.size() ==
              exact_group_chirp_samples,
          "descriptor-only repair must save exactly the second DATA-group chirp");
    CHECK(next_normal.size() == normal.size(),
          "per-request full anchor must not leak into the next encoder call");

    // Isolate the production-emitted descriptor prefix before feeding the RX.
    // Feeding the following DATA full chirp too would turn this contract test
    // into a sync-candidate-selection test (that separate path can prefer the
    // later full chirp in fading).  The prefix bytes/samples below still come
    // from the real repair encode; the throwaway encode is used only to obtain
    // the deterministic descriptor sample length.
    StreamingEncoder descriptor_sizer;
    configure(descriptor_sizer);
    const auto descriptor_shape = protocol::v2::ControlFrame::makeBurstHeader(
        "ALPHA", "BRAVO", /*seq=*/12, /*group_size=*/kGroup,
        /*cw_per_frame=*/kCw, kMod, kRate, /*flags=*/0);
    const size_t descriptor_samples =
        descriptor_sizer.encodeFrame(descriptor_shape.serialize()).size();
    CHECK(descriptor_samples > 0 && repair.size() > descriptor_samples,
          "repair burst must contain a complete descriptor prefix and DATA group");

    // The descriptor bit must announce the same full anchor whose extra samples
    // were established above, and must switch the next search from warm/light to full.
    std::vector<float> audio(48000, 0.0f);
    audio.insert(audio.end(), repair.begin(), repair.begin() + descriptor_samples);
    audio.resize(audio.size() + 96000, 0.0f);

    StreamingDecoder decoder;
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                                 cfg, kMod, kRate);
    decoder.applyPendingConfigForTesting();
    constexpr size_t kChunk = 1200;
    for (size_t pos = 0; pos < audio.size() && !decoder.hasBurstDescriptor();
         pos += kChunk) {
        const size_t n = std::min(kChunk, audio.size() - pos);
        decoder.feedAudio(audio.data() + pos, n);
        decoder.processBuffer();
    }

    CHECK(decoder.hasBurstDescriptor(),
          "receiver must consume the production-encoded repair descriptor");
    CHECK(decoder.lastBurstDescriptor().current_group_full_anchor,
          "repair descriptor must announce CURRENT_GROUP_FULL_ANCHOR");
    CHECK(decoder.expectsFullOFDMAnchorForTesting(),
          "announced repair must arm full-anchor acquisition for its DATA group");

    // Positive decode path for the new split ownership: its robust full descriptor
    // must announce LIGHT for the immediately-following DATA group, and that group
    // must decode under the production warm handoff with exact geometry provenance.
    std::vector<float> descriptor_only_audio(4800, 0.0f);
    descriptor_only_audio.insert(descriptor_only_audio.end(),
                                 descriptor_only_repair.begin(),
                                 descriptor_only_repair.end());
    descriptor_only_audio.resize(descriptor_only_audio.size() + 192000, 0.0f);

    StreamingDecoder light_decoder;
    light_decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                                       cfg, kMod, kRate);
    light_decoder.applyPendingConfigForTesting();
    bool light_group_fired = false;
    bool light_group_ok = false;
    bool light_geometry_proven = false;
    uint16_t light_group_mask = 0;
    bool light_saw_descriptor = false;
    bool light_descriptor_announced_full = false;
    light_decoder.setBurstGroupCallback(
        [&](uint16_t, const std::vector<Bytes>&, bool all_ok, float,
            uint16_t frame_mask, uint8_t, bool geometry_proven) {
            light_group_fired = true;
            light_group_ok = all_ok;
            light_group_mask = frame_mask;
            light_geometry_proven = geometry_proven;
        });
    constexpr size_t kLightChunk = 4800;
    for (size_t pos = 0;
         pos < descriptor_only_audio.size() && !light_group_fired;
         pos += kLightChunk) {
        const size_t n = std::min(kLightChunk,
                                  descriptor_only_audio.size() - pos);
        light_decoder.feedAudio(descriptor_only_audio.data() + pos, n);
        light_decoder.processBuffer();
        if (light_decoder.hasBurstDescriptor()) {
            light_saw_descriptor = true;
            light_descriptor_announced_full =
                light_decoder.lastBurstDescriptor().current_group_full_anchor;
        }
    }
    CHECK(light_saw_descriptor && !light_descriptor_announced_full,
          "descriptor-only repair must decode a robust descriptor that announces LIGHT DATA");
    CHECK(light_group_fired && light_group_ok && light_geometry_proven &&
              light_group_mask == 0x0003,
          "descriptor-only repair's light DATA group must decode with exact 2/2 provenance");
}

void test_repair_burst_recovers_weaker_descriptor_before_stronger_full_group() {
    constexpr Modulation kMod = Modulation::QPSK;
    constexpr CodeRate kRate = CodeRate::R3_4;
    constexpr int kGroup = 2;
    constexpr int kCw = 3;
    auto cfg = makeOFDMConfig(kMod, kRate);
    cfg.cp_mode = CyclicPrefixMode::MEDIUM;

    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(cfg);
    encoder.setDataMode(kMod, kRate);
    encoder.setFixedFrameCodewords(kCw);
    encoder.setBurstGroupSize(kGroup);
    encoder.setBurstDescriptorEnabled(true);
    encoder.setBurstDescriptorIdentity("ALPHA", "BRAVO");
    encoder.setBurstGroupSeq(44);

    std::vector<Bytes> frames;
    for (uint16_t seq = 0; seq < kGroup; ++seq) {
        frames.push_back(protocol::v2::makeFixedDataFrame(
            "ALPHA", "BRAVO", seq,
            Bytes(24, static_cast<uint8_t>(0x70 + seq)), kRate, kCw)
                             .serialize());
    }
    auto repair = encoder.encodeBurstLight(
        frames, BurstAnchorOptions{/*force_full_group_start=*/true});
    CHECK(!repair.empty(), "full-anchor repair burst must encode");

    // Weaken only the descriptor's dual chirp.  Its LTS/control payload remains
    // full strength, so once chronological acquisition selects the descriptor,
    // BURST_HEADER decoding itself is not the variable under test.  The later
    // DATA-group chirp remains strong and lands in the same 120k detector window.
    const size_t full_preamble = encoder.getWaveform()->generatePreamble().size();
    const size_t symbol_samples =
        static_cast<size_t>(encoder.getWaveform()->getSamplesPerSymbol());
    CHECK(full_preamble > 2 * symbol_samples,
          "repair fixture must expose chirp plus two LTS symbols");
    const size_t descriptor_chirp_samples = full_preamble - 2 * symbol_samples;
    CHECK(descriptor_chirp_samples < repair.size(),
          "descriptor chirp must fit inside repair burst");
    for (size_t i = 0; i < descriptor_chirp_samples; ++i) {
        repair[i] *= 0.25f;
    }

    // One real feed quantum of idle establishes the production geometry:
    // descriptor UP starts at 4,800; the stronger repair-group UP starts after
    // the 67,680-sample descriptor.  Deterministic noise makes the latter the
    // strongest normalized peak while leaving the hardened descriptor easy to
    // decode after the earlier-complete-pair recovery.
    std::vector<float> audio(4800, 0.0f);
    audio.insert(audio.end(), repair.begin(), repair.end());
    audio.resize(audio.size() + 192000, 0.0f);
    uint32_t noise_state = 0x20260802u;
    for (float& sample : audio) {
        noise_state = noise_state * 1664525u + 1013904223u;
        const float uniform =
            static_cast<float>((noise_state >> 8) & 0x00ffffffu) /
            static_cast<float>(0x01000000u);
        sample += (2.0f * uniform - 1.0f) * 0.02f;
    }

    // Prove the fixture really exercises the old failure, rather than merely
    // succeeding through an easy first-peak lock.  The legacy strongest-only
    // primitive must choose the later DATA up-chirp, and that pair's training
    // start must not yet fit in the first production-sized search window.
    auto* ofdm = dynamic_cast<OFDMChirpWaveform*>(encoder.getWaveform());
    CHECK(ofdm != nullptr && ofdm->getChirpSync() != nullptr,
          "repair fixture must expose the OFDM dual-chirp detector");
    constexpr size_t kFirstSearchWindow = 120000;
    const auto strongest = ofdm->getChirpSync()->detectDualChirp(
        SampleSpan(audio.data(), kFirstSearchWindow), 0.15f);
    CHECK(strongest.strongest_up_candidate_start >
              static_cast<int>(full_preamble),
          "fixture must make the later DATA chirp the strongest global candidate");
    const size_t chirp_samples = ofdm->getChirpSync()->getChirpSamples();
    const size_t gap_samples = static_cast<size_t>(
        cfg.sample_rate * ofdm->getChirpSync()->getConfig().gap_ms / 1000.0f);
    const bool strongest_training_readable =
        strongest.success && strongest.down_chirp_start >= 0 &&
        static_cast<size_t>(strongest.down_chirp_start) <= kFirstSearchWindow &&
        chirp_samples + gap_samples <=
            kFirstSearchWindow -
                static_cast<size_t>(strongest.down_chirp_start);
    CHECK(!strongest_training_readable,
          "fixture's stronger later candidate must be incomplete/unreadable in the first window");

    StreamingDecoder decoder;
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                                 cfg, kMod, kRate);
    decoder.setFixedFrameCodewords(8);  // deliberately stale pre-descriptor geometry
    decoder.setBurstGroupSize(4);
    decoder.applyPendingConfigForTesting();

    bool saw_descriptor = false;
    bool saw_current_full = false;
    bool group_fired = false;
    bool group_ok = false;
    bool geometry_proven = false;
    uint16_t group_mask = 0;
    decoder.setBurstGroupCallback(
        [&](uint16_t, const std::vector<Bytes>&, bool all_ok, float,
            uint16_t frame_mask, uint8_t, bool proven) {
            group_fired = true;
            group_ok = all_ok;
            group_mask = frame_mask;
            geometry_proven = proven;
        });

    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size() && !group_fired; pos += kChunk) {
        const size_t n = std::min(kChunk, audio.size() - pos);
        decoder.feedAudio(audio.data() + pos, n);
        decoder.processBuffer();
        if (decoder.hasBurstDescriptor()) {
            saw_descriptor = true;
            saw_current_full = saw_current_full ||
                decoder.lastBurstDescriptor().current_group_full_anchor;
        }
    }

    const auto descriptor = decoder.lastBurstDescriptor();
    CHECK(saw_descriptor && saw_current_full,
          "weaker repair descriptor must be acquired before the stronger DATA chirp and arm FULL");
    CHECK(descriptor.cw_per_frame == kCw && descriptor.group_size == kGroup,
          "recovered BURST_HEADER must retain the exact cw/group geometry");
    CHECK(group_fired && group_ok && geometry_proven && group_mask == 0x0003,
          "descriptor-proven repair DATA group must decode completely after recovery");
}

void test_burst_descriptor_regrids_stale_8psk_cw_count() {
    constexpr Modulation kMod = Modulation::QAM8;
    constexpr CodeRate kRate = CodeRate::R2_3;
    struct Geometry {
        int cw;
        int stale_rx_cw;
    };

    // Exercise the descriptor-control + multi-frame DATA receive path from a
    // stale receiver CW count: the receiver must consume cw_per_frame from the
    // descriptor.
    const Geometry geometries[] = {
        {12, 4},
    };

    auto normalize_physical_tail = [](const Bytes& bytes) {
        auto frame = protocol::v2::DataFrame::deserialize(bytes);
        if (!frame) return bytes;
        frame->flags = static_cast<uint8_t>(
            frame->flags & ~protocol::v2::Flags::PHYSICAL_BURST_END);
        return frame->serialize();
    };

    for (const auto geometry : geometries) {
        auto cfg = makeOFDMConfig(kMod, kRate);
        StreamingEncoder encoder;
        encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
        encoder.setOFDMConfig(cfg);
        encoder.setDataMode(kMod, kRate);
        encoder.setFixedFrameCodewords(geometry.cw);
        encoder.setBurstGroupSize(2);
        encoder.setBurstDescriptorEnabled(true);
        encoder.setBurstDescriptorIdentity("ALPHA", "BRAVO");
        encoder.setBurstGroupSeq(11);

        std::vector<Bytes> expected;
        for (uint16_t seq = 0; seq < 2; ++seq) {
            auto frame = protocol::v2::makeFixedDataFrame(
                "ALPHA", "BRAVO", seq,
                Bytes(48, static_cast<uint8_t>(0x50 + seq)), kRate,
                geometry.cw);
            expected.push_back(frame.serialize());
        }

        // Do not force another full anchor at the DATA group start: the
        // descriptor is already the full acquisition anchor, and production
        // intentionally follows it with the light group marker.
        const auto burst = encoder.encodeBurstLight(expected);
        CHECK(!burst.empty(), "descriptor-bearing 8PSK burst must encode");

        std::vector<float> audio(48000, 0.0f);
        audio.insert(audio.end(), burst.begin(), burst.end());
        audio.resize(audio.size() + 192000, 0.0f);

        StreamingDecoder decoder;
        decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                                     cfg, kMod, kRate);
        decoder.setFixedFrameCodewords(geometry.stale_rx_cw);
        decoder.setBurstGroupSize(4);
        decoder.applyPendingConfigForTesting();

        bool callback_fired = false;
        bool all_ok = false;
        bool geometry_proven = false;
        uint16_t callback_group_seq = 0;
        uint16_t callback_mask = 0;
        uint8_t callback_group_size = 0;
        std::vector<Bytes> decoded;
        decoder.setBurstGroupCallback(
            [&](uint16_t group_seq, const std::vector<Bytes>& frames,
                bool group_ok, float, uint16_t frame_mask,
                uint8_t group_size, bool proven) {
                callback_fired = true;
                callback_group_seq = group_seq;
                decoded = frames;
                all_ok = group_ok;
                callback_mask = frame_mask;
                callback_group_size = group_size;
                geometry_proven = proven;
            });

        constexpr size_t kChunk = 4800;
        for (size_t pos = 0; pos < audio.size() && !callback_fired;
             pos += kChunk) {
            const size_t n = std::min(kChunk, audio.size() - pos);
            decoder.feedAudio(audio.data() + pos, n);
            decoder.processBuffer();
        }

        CHECK(callback_fired && all_ok && geometry_proven,
              "descriptor-proven multi-frame 8PSK group must decode cleanly");
        CHECK(callback_group_seq == 11 && callback_group_size == 2 &&
                  callback_mask == 0x0003,
              "decoded group must retain descriptor sequence and two-frame mask");
        CHECK(decoded.size() == expected.size(),
              "decoded descriptor group must contain both logical DATA frames");
        for (size_t i = 0; i < expected.size() && i < decoded.size(); ++i) {
            CHECK(normalize_physical_tail(decoded[i]) ==
                      normalize_physical_tail(expected[i]),
                  "decoded DATA must equal input apart from physical-tail stamping");
        }

        const auto descriptor = decoder.lastBurstDescriptor();
        CHECK(descriptor.cw_per_frame == geometry.cw &&
                  descriptor.group_size == 2 &&
                  descriptor.modulation == kMod &&
                  descriptor.code_rate == kRate,
              "receiver must cache the exact cw/mod/rate descriptor geometry");
    }
}

void test_descriptor_mode_hop_preserves_live_geometry() {
    constexpr Modulation kTargetMod = Modulation::QAM8;
    constexpr CodeRate kTargetRate = CodeRate::R2_3;
    constexpr int kCw = 4;
    constexpr int kGroup = 2;
    const auto target_cfg = makeOFDMConfig(kTargetMod, kTargetRate);

    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(target_cfg);
    encoder.setDataMode(kTargetMod, kTargetRate);
    encoder.setFixedFrameCodewords(kCw);
    encoder.setBurstGroupSize(kGroup);
    encoder.setBurstDescriptorEnabled(true);
    encoder.setBurstDescriptorIdentity("ALPHA", "BRAVO");
    encoder.setBurstGroupSeq(31);

    std::vector<Bytes> frames;
    for (uint16_t seq = 0; seq < kGroup; ++seq) {
        frames.push_back(protocol::v2::makeFixedDataFrame(
            "ALPHA", "BRAVO", seq,
            Bytes(48, static_cast<uint8_t>(0x60 + seq)), kTargetRate,
            kCw).serialize());
    }
    const auto burst = encoder.encodeBurstLight(frames);
    CHECK(!burst.empty(), "mode-hop burst must encode");

    std::vector<float> audio(48000, 0.0f);
    audio.insert(audio.end(), burst.begin(), burst.end());
    audio.resize(audio.size() + 192000, 0.0f);

    StreamingDecoder decoder;
    const auto source_cfg = makeOFDMConfig(Modulation::QPSK, CodeRate::R3_4);
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                                 source_cfg, Modulation::QPSK, CodeRate::R3_4);
    decoder.setFixedFrameCodewords(8);
    decoder.setBurstGroupSize(4);
    decoder.applyPendingConfigForTesting();

    StreamingDecoder z27_reference;
    z27_reference.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                                       target_cfg, kTargetMod, kTargetRate);
    z27_reference.applyPendingConfigForTesting();
    const size_t z27_samples =
        z27_reference.waveformFrameSamplesForTesting(kCw);

    bool mode_hop_announced = false;
    decoder.setDescriptorModeChangeCallback(
        [&](Modulation mod, CodeRate rate, int cw) {
            mode_hop_announced =
                mod == kTargetMod && rate == kTargetRate && cw == kCw;
            decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                                         target_cfg, mod, rate);
        });

    bool group_fired = false;
    bool group_ok = false;
    uint16_t group_mask = 0;
    decoder.setBurstGroupCallback(
        [&](uint16_t, const std::vector<Bytes>&, bool all_ok, float,
            uint16_t frame_mask, uint8_t, bool) {
            group_fired = true;
            group_ok = all_ok;
            group_mask = frame_mask;
        });

    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size() && !group_fired; pos += kChunk) {
        const size_t n = std::min(kChunk, audio.size() - pos);
        decoder.feedAudio(audio.data() + pos, n);
        decoder.processBuffer();
    }

    CHECK(mode_hop_announced,
          "BURST_HEADER must announce the 8PSK R2/3 mode hop");
    CHECK(group_fired && group_ok && group_mask == 0x0003,
          "mode-hop rebuild must keep the descriptor geometry through DATA decode");
    CHECK(!decoder.hasBurstDescriptor(),
          "successful group completion must retire descriptor geometry");
    CHECK(decoder.waveformFrameSamplesForTesting(kCw) == z27_samples,
          "post-mode-hop group cleanup must leave the target waveform sizing");
}

void test_timeout_abort_retires_descriptor_before_callback() {
    constexpr Modulation kMod = Modulation::QAM8;
    constexpr CodeRate kRate = CodeRate::R2_3;
    constexpr int kCw = 4;
    constexpr int kGroup = 2;
    const auto cfg = makeOFDMConfig(kMod, kRate);

    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(cfg);
    encoder.setDataMode(kMod, kRate);
    encoder.setFixedFrameCodewords(kCw);
    encoder.setBurstGroupSize(kGroup);
    encoder.setBurstDescriptorEnabled(true);
    encoder.setBurstDescriptorIdentity("ALPHA", "BRAVO");
    encoder.setBurstGroupSeq(32);

    std::vector<Bytes> frames;
    for (uint16_t seq = 0; seq < kGroup; ++seq) {
        frames.push_back(protocol::v2::makeFixedDataFrame(
            "ALPHA", "BRAVO", seq, Bytes(32, 0x72), kRate, kCw)
                             .serialize());
    }
    const auto burst = encoder.encodeBurstLight(frames);
    CHECK(!burst.empty(), "descriptor-backed timeout fixture must encode");

    std::vector<float> audio(48000, 0.0f);
    audio.insert(audio.end(), burst.begin(), burst.end());
    audio.resize(audio.size() + 192000, 0.0f);

    StreamingDecoder decoder;
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                                 cfg, kMod, kRate);
    decoder.setFixedFrameCodewords(12);
    decoder.setBurstGroupSize(4);
    decoder.applyPendingConfigForTesting();
    const size_t z27_samples = decoder.waveformFrameSamplesForTesting(kCw);

    bool callback_fired = false;
    bool callback_ok = true;
    bool callback_geometry_proven = false;
    size_t samples_at_callback = 0;
    float cfo_at_callback = 99.0f;
    bool warm_cfo_at_callback = true;
    decoder.setBurstGroupCallback(
        [&](uint16_t, const std::vector<Bytes>&, bool all_ok, float,
            uint16_t, uint8_t, bool geometry_proven) {
            callback_fired = true;
            callback_ok = all_ok;
            callback_geometry_proven = geometry_proven;
            samples_at_callback = decoder.waveformFrameSamplesForTesting(kCw);
            cfo_at_callback = decoder.getLastCFO();
            warm_cfo_at_callback = decoder.warmCFOCertifiedForTesting();
        });

    bool armed = false;
    constexpr size_t kChunk = 1200;
    for (size_t pos = 0; pos < audio.size() && !armed; pos += kChunk) {
        const size_t n = std::min(kChunk, audio.size() - pos);
        decoder.feedAudio(audio.data() + pos, n);
        decoder.processBuffer();
        armed = decoder.stateForTesting() == DecoderState::BURST_ACCUMULATING;
    }

    CHECK(armed && decoder.hasBurstDescriptor(),
          "timeout fixture must first arm from the wire descriptor");
    CHECK(decoder.warmCFOCertifiedForTesting(),
          "valid descriptor must establish the timeout fixture's CFO snapshot");

    // A timed-out group may already have ingested unverified pilot residuals.
    // Poison the mutable value exactly like the live partial-group incident and
    // require reconciliation before the synchronous failed-group callback.
    decoder.setKnownCFO(-0.79f);

    decoder.expireBurstTimeoutForTesting();
    const float zero = 0.0f;
    decoder.feedAudio(&zero, 1);
    decoder.processBuffer();

    CHECK(callback_fired && !callback_ok && callback_geometry_proven,
          "descriptor-backed timeout must emit one proven failed-group callback");
    CHECK(samples_at_callback == z27_samples,
          "timeout must keep the live frame geometry at its synchronous callback");
    CHECK(std::abs(cfo_at_callback) < 0.25f && !warm_cfo_at_callback,
          "timeout callback must observe restored numeric CFO with warm trust revoked");
    CHECK(decoder.stateForTesting() == DecoderState::SEARCHING &&
              !decoder.hasBurstDescriptor(),
          "timeout cleanup must leave no descriptor state behind");
}

void test_decoder_lifecycle_clears_anchored_backstop_epoch() {
    StreamingDecoder decoder;

    decoder.armAnchoredBurstBackstopForTesting(987654);
    CHECK(decoder.anchoredBurstBackstopArmedForTesting(),
          "fixture should arm the anchored no-group backstop");
    CHECK(decoder.anchoredBurstBackstopArmAbsForTesting() == 987654,
          "fixture should retain the old receive epoch's absolute sample identity");

    decoder.reset();
    CHECK(!decoder.anchoredBurstBackstopArmedForTesting(),
          "sample-clock reset must disarm the anchored no-group backstop");
    CHECK(decoder.anchoredBurstBackstopArmAbsForTesting() == 0,
          "sample-clock reset must clear the stale absolute arm timestamp");

    decoder.armAnchoredBurstBackstopForTesting(456789);
    decoder.setMode(protocol::WaveformMode::OFDM_CHIRP, true);
    CHECK(!decoder.anchoredBurstBackstopArmedForTesting(),
          "waveform/session transition must disarm the old anchored backstop");
    CHECK(decoder.anchoredBurstBackstopArmAbsForTesting() == 0,
          "waveform/session transition must clear the old anchor epoch");

    // A connection-state-only transition takes the same setMode lifecycle path.
    decoder.armAnchoredBurstBackstopForTesting(123456);
    decoder.setMode(protocol::WaveformMode::OFDM_CHIRP, false);
    CHECK(!decoder.anchoredBurstBackstopArmedForTesting(),
          "connection epoch transition must disarm the anchored backstop");
    CHECK(decoder.anchoredBurstBackstopArmAbsForTesting() == 0,
          "connection epoch transition must clear the absolute arm timestamp");
}

// BUG-CHIRP-SEARCH-SEGV residual: setOFDMConfig runs on the protocol / GUI thread and replaced
// waveform_ inline, destroying the object the decode thread may be searching inside (it calls the
// waveform through a raw pointer without the ring mutex) - the use-after-free setMode was fixed for
// (BUG-DISCONNECT-WAVEFORM-SWAP-SIGSEGV, deferred reclamation). The replaced waveform must be parked
// for the decode thread to free at the top of its next iteration, like setMode's.
void test_ofdm_config_retires_the_replaced_waveform() {
    // A non-connected OFDM decoder: the one state in which setOFDMConfig rebuilds the waveform.
    StreamingDecoder decoder;
    decoder.setMode(protocol::WaveformMode::OFDM_CHIRP, false);
    const IWaveform* searched = decoder.waveformForTesting();
    const size_t parked_before = decoder.retiredWaveformsForTesting();
    decoder.setOFDMConfig(makeOFDMConfig(Modulation::QPSK, CodeRate::R1_2));
    CHECK(decoder.waveformForTesting() != nullptr && decoder.waveformForTesting() != searched,
          "setOFDMConfig rebuilds a non-connected OFDM decoder's waveform");
    CHECK(decoder.retiredWaveformsForTesting() == parked_before + 1,
          "the replaced waveform is parked for the decode thread, not destroyed under its search");
    // The decode thread may still be inside it: it is alive (a freed object fails under ASan).
    CHECK(searched->getSamplesPerSymbol() > 0, "the replaced waveform is still a live object");

    // And under a running decode thread: its chirp search runs while the main thread keeps
    // reconfiguring (a smoke test here; the use-after-free check under the sanitizer build).
    std::atomic<bool> stop{false};
    std::thread decode([&] {
        while (!stop.load()) decoder.processBuffer();
    });
    std::vector<float> chunk(960);
    uint32_t lcg = 12345;
    for (int i = 0; i < 150; ++i) {
        for (auto& v : chunk) {
            lcg = lcg * 1664525u + 1013904223u;
            v = (static_cast<float>(lcg >> 8) / 16777216.0f - 0.5f) * 0.02f;
        }
        decoder.feedAudio(chunk.data(), chunk.size());
        decoder.setOFDMConfig(makeOFDMConfig(Modulation::QPSK,
                                             (i % 2) ? CodeRate::R1_2 : CodeRate::R2_3));
    }
    stop.store(true);
    decoder.stop();
    decode.join();
    CHECK(decoder.waveformForTesting() != nullptr,
          "the decoder survives reconfiguration under a running search");
}

void test_control_only_teardown_accepts_control_and_rejects_data_fallback() {
    constexpr Modulation kDataMod = Modulation::QAM8;
    constexpr CodeRate kDataRate = CodeRate::R2_3;
    constexpr int kDataCw = 12;
    const auto cfg = makeOFDMConfig(kDataMod, kDataRate);

    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(cfg);
    encoder.setDataMode(kDataMod, kDataRate);
    encoder.setFixedFrameCodewords(kDataCw);

    const Bytes data = protocol::v2::makeFixedDataFrame(
        "ALPHA", "BRAVO", 9, Bytes(64, 0x5A), kDataRate, kDataCw).serialize();
    const Bytes ack = protocol::v2::ControlFrame::makeAck(
        "ALPHA", "BRAVO", 9).serialize();
    const auto data_tx = encoder.encodeFrame(data);
    const auto ack_tx = encoder.encodeFrame(ack);
    CHECK(!data_tx.empty() && !ack_tx.empty(),
          "teardown fixture must encode both DATA and hardened control frames");

    // The air gate after each chunk: its peak, and its peak once the frame's air is over.
    struct AirGate {
        uint64_t peak = 0;
        uint64_t after_frame = 0;
    };
    auto feed_one = [&](const std::vector<float>& tx, int& data_callbacks,
                        int& ack_callbacks, AirGate* gate = nullptr) {
        StreamingDecoder decoder;
        decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                                     cfg, kDataMod, kDataRate);
        decoder.setFixedFrameCodewords(kDataCw);
        decoder.applyPendingConfigForTesting();
        decoder.setControlOnlyReceive(true);
        decoder.expectFullOFDMAnchorOnce();
        decoder.setFrameCallback([&](const DecodeResult& result) {
            if (!result.success) return;
            const auto hdr = protocol::v2::parseHeader(result.frame_data);
            if (!hdr.valid) return;
            if (hdr.type == protocol::v2::FrameType::DATA) {
                ++data_callbacks;
            } else if (protocol::v2::isControlFrame(hdr.type)) {
                ++ack_callbacks;
            }
        });

        std::vector<float> audio(48000, 0.0f);
        audio.insert(audio.end(), tx.begin(), tx.end());
        audio.resize(audio.size() + 192000, 0.0f);
        constexpr size_t kChunk = 4800;
        const size_t frame_air_end = 48000 + tx.size();
        for (size_t pos = 0; pos < audio.size(); pos += kChunk) {
            const size_t n = std::min(kChunk, audio.size() - pos);
            decoder.feedAudio(audio.data() + pos, n);
            decoder.processBuffer();
            if (gate) {
                const uint64_t air = decoder.burstAirSamplesRemaining();
                gate->peak = std::max(gate->peak, air);
                if (pos + n >= frame_air_end + kChunk) {
                    gate->after_frame = std::max(gate->after_frame, air);
                }
            }
        }
        CHECK(decoder.controlOnlyReceiveForTesting(),
              "teardown control-only receive gate must remain armed");
    };

    int data_callbacks = 0;
    int ack_callbacks = 0;
    AirGate data_gate;
    feed_one(data_tx, data_callbacks, ack_callbacks, &data_gate);
    CHECK(data_callbacks == 0 && ack_callbacks == 0,
          "a valid connected DATA waveform must not fall through during teardown");
    // BUG-TEARDOWN-GATE-LIVELOCK: the DATA frame's chirp arms the air gate (its 12 s ceiling of the
    // longest turn); the teardown receiver rejects the frame, and the gate ends with it. Held at the
    // ceiling, a peer resending faster than 12 s kept the close's retry from ever keying.
    std::printf("teardown DATA candidate: air gate peak %.2f s, %.2f s left once the frame's air ended\n",
                static_cast<double>(data_gate.peak) / 48000.0,
                static_cast<double>(data_gate.after_frame) / 48000.0);
    CHECK(data_gate.peak > 0, "the DATA frame's chirp anchor arms the air gate");
    CHECK(data_gate.after_frame == 0,
          "a rejected teardown candidate's air gate ends with the frame it heads");

    feed_one(ack_tx, data_callbacks, ack_callbacks);
    CHECK(data_callbacks == 0 && ack_callbacks == 1,
          "teardown must still decode the hardened QPSK R1/4 control profile");
}

void test_control_only_transition_retires_stale_data_wait_for_disconnect_ack() {
    constexpr Modulation kDataMod = Modulation::QAM8;
    constexpr CodeRate kDataRate = CodeRate::R2_3;
    constexpr int kDataCw = 12;
    const auto cfg = makeOFDMConfig(kDataMod, kDataRate);

    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(cfg);
    encoder.setDataMode(kDataMod, kDataRate);
    encoder.setFixedFrameCodewords(kDataCw);

    const Bytes data = protocol::v2::makeFixedDataFrame(
        "ALPHA", "BRAVO", 41, Bytes(64, 0xA5), kDataRate, kDataCw).serialize();
    const Bytes disconnect_ack = protocol::v2::ControlFrame::makeAck(
        "ALPHA", "BRAVO", protocol::v2::DISCONNECT_SEQ).serialize();
    const auto data_tx = encoder.encodeFrameLight(data);
    const auto ack_light_reference = encoder.encodeFrameLight(disconnect_ack);
    const auto ack_tx = encoder.encodeFrame(disconnect_ack);
    CHECK(!data_tx.empty() && !ack_light_reference.empty() && !ack_tx.empty(),
          "transition fixture must encode DATA and hardened disconnect ACK");

    StreamingDecoder decoder;
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                                 cfg, kDataMod, kDataRate);
    decoder.setFixedFrameCodewords(kDataCw);
    decoder.applyPendingConfigForTesting();
    decoder.clearFullOFDMAnchorExpectation();

    int data_callbacks = 0;
    int disconnect_ack_callbacks = 0;
    decoder.setFrameCallback([&](const DecodeResult& result) {
        if (!result.success) return;
        const auto hdr = protocol::v2::parseHeader(result.frame_data);
        if (!hdr.valid) return;
        if (hdr.type == protocol::v2::FrameType::DATA) {
            ++data_callbacks;
        } else if (hdr.type == protocol::v2::FrameType::ACK &&
                   hdr.seq == protocol::v2::DISCONNECT_SEQ) {
            ++disconnect_ack_callbacks;
        }
    });

    // Drive one decoder through a connected DATA control-first rejection and
    // stop as soon as its fixed-CW continuation is armed.  The remainder of the
    // DATA frame is deliberately never supplied: this models teardown beginning
    // while the decoder is waiting on stale DATA geometry.
    std::vector<float> candidate_audio(2400, 0.0f);
    const size_t candidate_prefix =
        std::min(data_tx.size(), ack_light_reference.size());
    candidate_audio.insert(candidate_audio.end(), data_tx.begin(),
                           data_tx.begin() + candidate_prefix);
    // With no warm prediction the connected search is the group-start (frame-structure) search:
    // the first pass probes the leading silence and steps the cursor one search step (100 ms),
    // the next needs a whole structure window from there. Silence after the prefix up to that,
    // still far short of the 12-CW body.
    constexpr size_t kSearchStepSamples = 4800;  // StreamingDecoder::CORRELATION_STEP
    const size_t structure_window = sync::SyncController::structureSearchWindowSamples(
        OFDMChirpWaveform(cfg).frameStructureSpanSamples());
    candidate_audio.resize(
        std::max(candidate_audio.size(), kSearchStepSamples + structure_window), 0.0f);
    CHECK(candidate_audio.size() - 2400 < data_tx.size(),
          "the candidate fixture must stay short of the whole DATA frame");
    constexpr size_t kChunk = 2400;
    decoder.feedAudio(candidate_audio.data(), candidate_audio.size());
    decoder.processBuffer();

    // Search may need a few state-machine wakeups after the deliberately short
    // candidate stops.  One-sample ticks advance the decoder without supplying
    // anything close to the missing fixed-CW body.
    const float silence = 0.0f;
    for (int tick = 0;
         tick < 128 && decoder.pendingTotalCodewordsForTesting() == 0;
         ++tick) {
        decoder.feedAudio(&silence, 1);
        decoder.processBuffer();
    }
    CHECK(decoder.pendingTotalCodewordsForTesting() == kDataCw &&
              decoder.stateForTesting() == DecoderState::SYNC_FOUND,
          "connected DATA candidate must arm the 12-CW continuation before teardown");
    CHECK(data_callbacks == 0 && disconnect_ack_callbacks == 0,
          "truncated DATA candidate must not emit a frame callback");

    decoder.setControlOnlyReceive(true);

    // Two one-sample wakeups are enough to cross readiness and reject the old
    // candidate as illegal teardown traffic.  This assertion is the regression:
    // the decoder must not wait for the missing 12-CW DATA body before it can
    // return to SEARCHING for the disconnect ACK.
    decoder.feedAudio(&silence, 1);
    decoder.processBuffer();
    CHECK(decoder.pendingTotalCodewordsForTesting() == 0 &&
              decoder.stateForTesting() == DecoderState::DECODING,
          "control-only transition must retire stale DATA geometry at readiness");
    decoder.feedAudio(&silence, 1);
    decoder.processBuffer();
    CHECK(decoder.stateForTesting() == DecoderState::SEARCHING,
          "failed pre-transition DATA candidate must return directly to control search");
    CHECK(data_callbacks == 0 && disconnect_ack_callbacks == 0,
          "control-only transition must not surface the failed DATA candidate");

    decoder.expectFullOFDMAnchorOnce();
    std::vector<float> teardown_audio(48000, 0.0f);
    teardown_audio.insert(teardown_audio.end(), ack_tx.begin(), ack_tx.end());
    teardown_audio.resize(teardown_audio.size() + 192000, 0.0f);
    for (size_t pos = 0; pos < teardown_audio.size(); pos += kChunk) {
        const size_t n = std::min(kChunk, teardown_audio.size() - pos);
        decoder.feedAudio(teardown_audio.data() + pos, n);
        decoder.processBuffer();
    }

    CHECK(data_callbacks == 0,
          "teardown transition must never fall back to DATA delivery");
    CHECK(disconnect_ack_callbacks == 1,
          "same decoder must deliver the hardened disconnect ACK exactly once");
    CHECK(decoder.controlOnlyReceiveForTesting(),
          "control-only receive must remain armed throughout teardown");
}

std::vector<float> makeEvmLifecycleFrame(const ModemConfig& cfg,
                                         float noise_amplitude,
                                         uint32_t seed) {
    OFDMChirpWaveform tx(cfg);
    Bytes encoded(81);  // one Z27 LDPC-sized air block
    for (size_t i = 0; i < encoded.size(); ++i) {
        encoded[i] = static_cast<uint8_t>(0x31u + 37u * i);
    }
    auto samples = tx.generateDataPreamble();
    const auto data = tx.modulate(encoded);
    samples.insert(samples.end(), data.begin(), data.end());

    // Deterministic zero-mean broadband perturbation. It is deliberately added
    // after TX generation so the two fixtures differ only in received scatter.
    for (float& sample : samples) {
        seed = seed * 1664525u + 1013904223u;
        const float u = static_cast<float>((seed >> 8) & 0x00ffffffu) /
                        static_cast<float>(0x01000000u);
        sample += noise_amplitude * (2.0f * u - 1.0f);
    }
    return samples;
}

void test_evm_is_finalized_and_consumed_on_its_own_frame() {
    const auto cfg = makeOFDMConfig(Modulation::QPSK, CodeRate::R1_2);
    const auto clean = makeEvmLifecycleFrame(cfg, 0.0002f, 0x13579BDFu);
    const auto noisy = makeEvmLifecycleFrame(cfg, 0.5000f, 0x2468ACE1u);

    OFDMChirpWaveform rx(cfg);
    CHECK(rx.process(SampleSpan(clean.data(), clean.size())),
          "clean EVM lifecycle frame must finish demodulation");
    float clean_db = 0.0f;
    size_t clean_carriers = 0;
    CHECK(rx.takeEvmSnrEstimate(clean_db, clean_carriers) &&
              std::isfinite(clean_db) && clean_carriers > 0,
          "frame 1 must publish its finalized post-EQ EVM immediately");
    float duplicate_db = 0.0f;
    size_t duplicate_carriers = 0;
    CHECK(!rx.takeEvmSnrEstimate(duplicate_db, duplicate_carriers),
          "a finalized frame-local EVM observation must be one-shot");

    CHECK(rx.process(SampleSpan(noisy.data(), noisy.size())),
          "noisy EVM lifecycle frame must finish demodulation");
    float noisy_db = 0.0f;
    size_t noisy_carriers = 0;
    CHECK(rx.takeEvmSnrEstimate(noisy_db, noisy_carriers) &&
              std::isfinite(noisy_db) && noisy_carriers == clean_carriers,
          "frame 2 must publish its own finalized EVM with matching geometry");
    CHECK(clean_db > noisy_db + 1.0f,
          "immediate EVM readings must align clean frame 1 above noisy frame 2");

    // Leave a fresh value unread, then begin an invalid pass. The invalid pass
    // must revoke it before returning: erasure/no-process callers cannot borrow
    // the preceding frame's metric.
    CHECK(rx.process(SampleSpan(clean.data(), clean.size())),
          "third EVM lifecycle frame must finish demodulation");
    const float too_short = 0.0f;
    CHECK(!rx.process(SampleSpan(&too_short, 1)),
          "too-short EVM lifecycle pass must fail demodulation");
    CHECK(!rx.takeEvmSnrEstimate(duplicate_db, duplicate_carriers),
          "failed pass must invalidate an unread predecessor observation");
}

void test_group_evm_requires_complete_coverage_and_includes_tail() {
    StreamingDecoder decoder;
    std::vector<DecodeResult> metrics(3);
    const float db[] = {20.0f, 14.0f, 5.0f};
    const size_t carriers[] = {100, 200, 400};
    double weighted_error = 0.0;
    size_t total_carriers = 0;
    for (size_t i = 0; i < metrics.size(); ++i) {
        metrics[i].has_evm_snr_db = true;
        metrics[i].evm_snr_db = db[i];
        metrics[i].evm_carrier_count = carriers[i];
        weighted_error += static_cast<double>(carriers[i]) *
                          std::pow(10.0, -static_cast<double>(db[i]) / 10.0);
        total_carriers += carriers[i];
    }
    const float expected = static_cast<float>(
        -10.0 * std::log10(weighted_error / static_cast<double>(total_carriers)));

    decoder.finalizeGroupEvmForTesting(metrics, /*geometry_proven=*/true, 3);
    CHECK(decoder.hasLastEvmSnr() &&
              std::abs(decoder.getLastEvmSnrDb() - expected) < 1.0e-4f,
          "group EVM must pool every fresh frame in linear error-energy space");
    const auto& frame_db = decoder.getLastGroupEvmSnrFrames();
    const auto& frame_counts = decoder.getLastGroupEvmCarrierCounts();
    CHECK(frame_db.size() == 3 && frame_counts.size() == 3 &&
              frame_db[2] == db[2] && frame_counts[2] == carriers[2],
          "group EVM coverage must retain the finalized tail observation");
    const float without_tail = static_cast<float>(-10.0 * std::log10(
        (100.0 * std::pow(10.0, -2.0) +
         200.0 * std::pow(10.0, -1.4)) / 300.0));
    CHECK(std::abs(decoder.getLastEvmSnrDb() - without_tail) > 1.0f,
          "group EVM scalar must materially include, not omit, the tail frame");

    auto missing_tail = metrics;
    missing_tail.pop_back();
    decoder.finalizeGroupEvmForTesting(missing_tail, /*geometry_proven=*/true, 3);
    CHECK(!decoder.hasLastEvmSnr(),
          "missing physical tail must invalidate the group EVM scalar");

    auto erased_tail = metrics;
    erased_tail.back().has_evm_snr_db = false;
    erased_tail.back().evm_carrier_count = 0;
    decoder.finalizeGroupEvmForTesting(erased_tail, /*geometry_proven=*/true, 3);
    CHECK(!decoder.hasLastEvmSnr(),
          "no-process tail erasure must invalidate rather than survivor-average EVM");

    decoder.finalizeGroupEvmForTesting(metrics, /*geometry_proven=*/false, 3);
    CHECK(!decoder.hasLastEvmSnr(),
          "unproven group geometry must not publish an EVM scalar");
}

}  // namespace

int main() {
    LogLevel level = LogLevel::ERROR;
    if (const char* env = std::getenv("ULTRA_LOG_LEVEL")) {
        parseLogLevel(env, level);
    }
    setLogLevel(level);

    test_coherent_ofdm_config_match();
    test_burst_group_clamps_match();
    test_decoder_buffer_capacity_policy();
    test_forced_full_preamble_is_one_shot();
    test_multi_frame_ofdm_burst_starts_with_full_anchor();
    test_single_frame_ofdm_burst_uses_full_anchor();
    test_connected_ofdm_config_arms_full_anchor();
    test_burst_header_current_anchor_controls_receiver_search();
    test_per_request_full_anchor_matches_descriptor_and_phy();
    test_repair_burst_recovers_weaker_descriptor_before_stronger_full_group();
    test_burst_descriptor_regrids_stale_8psk_cw_count();
    test_descriptor_mode_hop_preserves_live_geometry();
    test_timeout_abort_retires_descriptor_before_callback();
    test_decoder_lifecycle_clears_anchored_backstop_epoch();
    test_ofdm_config_retires_the_replaced_waveform();
    test_control_only_teardown_accepts_control_and_rejects_data_fallback();
    test_control_only_transition_retires_stale_data_wait_for_disconnect_ack();
    test_evm_is_finalized_and_consumed_on_its_own_frame();
    test_group_evm_requires_complete_coverage_and_includes_tail();
    test_hypothesis_ledger_bookkeeping();
    test_certified_cfo_step_adopted_only_on_crc_pass();
    test_failed_frame_retried_at_its_pilot_cfo_reading();
    test_uncertified_lts_correction_reaches_the_tracker();
    test_failed_frame_leaves_cfo_tracker_as_found();

    if (tests_failed != 0) {
        std::cout << "StreamingConfig: " << (tests_run - tests_failed)
                  << "/" << tests_run << " passed\n";
        return 1;
    }

    std::cout << "StreamingConfig: " << tests_run << "/" << tests_run << " passed\n";
    return 0;
}
