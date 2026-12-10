// test_burst_stale_geometry.cpp
//
// BUG-BURST-STALE-GEOMETRY — regression gate for BOTH defects on the
// burst group-start path. They are independent and this file pins each one:
//
//   (A) TRUNCATION / ALIGNMENT — the defect that produces the operator-visible
//       TIMEOUT. checkIfReadyToDecode releases the group-start frame once `available`
//       clears the requirement IT computed; if the requirement then GROWS before
//       decodeCurrentFrame runs (a deferred profile apply at the top of the next
//       processBuffer or a GUI-thread setFixedFrameCodewords),
//       `frame_len = std::min(frame_len, available)` silently TRUNCATES
//       frame 1. burst_next_pos_ AND burst_data_start_abs_ are both derived from that
//       length, so the whole group lands early; refreshBurstAirEnd() inherits the
//       error and the half-duplex ack interlock opens INSIDE the sender's own
//       key-down. The ack is transmitted into the peer's transmission, is lost, and
//       the sender eats a full ARQ RTO.
//       FIX: never arm a burst group from a truncated frame — defer and retry.
//
//   (B) STALE GEOMETRY. A missed BURST_HEADER descriptor after a rung switch leaves
//       the receiver slicing with the PREVIOUS rung's geometry: the group is lost
//       and ARQ resends it. When the wire is still the latched rung (C, D) a missed
//       descriptor costs nothing: the group decodes from the latched geometry.
//
// (A) is an unconditional correctness repair.
//
// Harness: real StreamingEncoder -> in-memory samples -> real StreamingDecoder, fed
// in 4800-sample chunks with one processBuffer() per chunk (single-threaded, no audio
// thread), copied from test_ofdm_snr_calibration.cpp. NO channel impairment: these
// are GEOMETRY defects, and a clean channel makes the fail/pass split structural
// rather than statistical.

#include "sync/acquisition_mode.hpp"
#include "gui/modem/streaming_decoder.hpp"
#include "gui/modem/streaming_encoder.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/logging.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/timing_profiler.hpp"
#include "ultra/types.hpp"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;

namespace {

using Bytes = std::vector<uint8_t>;

int g_failures = 0;

#define EXPECT(cond)                                                            \
    do {                                                                        \
        if (!(cond)) {                                                          \
            ++g_failures;                                                       \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);\
        }                                                                       \
    } while (0)

// Production wideband OFDM geometry (mirrors measure_ack_fer::makeOFDMConfig and
// test_ofdm_snr_calibration::ofdmGeometry): FFT 1024, 59 carriers, LONG CP, pilots
// at the production adaptive spacing for the rung.
ModemConfig ofdmGeometry(Modulation mod, CodeRate rate) {
    ModemConfig cfg;
    cfg.fft_size = 1024;
    cfg.num_carriers = 59;
    cfg.sample_rate = 48000;
    cfg.center_freq = 1500.0f;
    cfg.cp_mode = CyclicPrefixMode::LONG;
    cfg.modulation = mod;
    cfg.code_rate = rate;
    cfg.use_pilots = true;
    cfg.pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(mod, rate);
    return cfg;
}

struct BurstResult {
    bool fired = false;
    int unknown_outcomes = 0;
    int backstop_callbacks = 0;
    bool backstop_payload_seen = false;
    bool group_before_backstop = false;
    size_t backstop_arm_abs = 0;
    size_t backstop_fed = 0;
    uint16_t frame_mask = 0;
    bool all_ok = false;
    uint8_t group_size = 0;
    size_t samples_at_callback = 0;   // fed-sample offset when the group finalized
    uint64_t air_remaining_at_callback = 0;
    int frames_recovered = 0;
    uint32_t truncated_holds = 0;     // guard (A) fired this many times
    bool truncation_hold_active = false;
};

struct MarkerProvenanceResult {
    int callbacks = 0;
    int unknown_outcomes = 0;
    uint16_t frame_mask = 0;
    bool all_ok = false;
    bool geometry_proven = false;
    uint8_t group_size = 0;
    int frames_recovered = 0;
};

struct PhysicalTailGroupResult {
    int callbacks = 0;
    int unknown_outcomes = 0;
    uint16_t frame_mask = 0;
    bool all_ok = false;
    bool geometry_proven = false;
    uint8_t group_size = 0;
    int frames_recovered = 0;
    size_t samples_at_callback = 0;
    size_t physical_end_sample = 0;
    uint64_t fixed_decode_calls = 0;
};

struct StandaloneGateResult {
    int callbacks = 0;
    int backstop_callbacks = 0;
    bool backstop_payload_seen = false;
    bool physical_complete = false;
    uint64_t air_remaining_at_callback = 0;
    uint64_t one_sample_before_deadline = 0;
    uint64_t at_deadline = 0;
};

struct FailedAnchorGateResult {
    int callbacks = 0;
    int backstop_callbacks = 0;
    uint64_t before_reset = 0;
    uint64_t after_reset = 0;
};

// Build the group's serialized DATA frames. cw MUST be stamped into the frame
// (byte 12) or the encoder sizes the physical frame from the header instead.
std::vector<Bytes> makeGroupFrames(int group_size, CodeRate rate, int cw) {
    std::vector<Bytes> frames;
    for (int f = 0; f < group_size; ++f) {
        Bytes payload(20, static_cast<uint8_t>(0x40 + f));
        auto frame = v2::makeFixedDataFrame("ALPHA", "BRAVO",
                                            static_cast<uint16_t>(f), payload, rate,
                                            cw);
        frames.push_back(frame.serialize());
    }
    return frames;
}

bool sameLogicalDataFrame(const Bytes& a, const Bytes& b) {
    auto normalize = [](const Bytes& bytes) {
        auto frame = v2::DataFrame::deserialize(bytes);
        if (!frame) return bytes;
        frame->flags = static_cast<uint8_t>(
            frame->flags & ~v2::Flags::PHYSICAL_BURST_END);
        return frame->serialize();
    };
    return normalize(a) == normalize(b);
}

std::vector<float> withSilence(const std::vector<float>& burst) {
    std::vector<float> audio(48000, 0.0f);   // 1 s lead-in for chirp search
    audio.insert(audio.end(), burst.begin(), burst.end());
    audio.resize(audio.size() + 192000, 0.0f);  // 4 s trailing room for the tail frame
    return audio;
}

void feedSilenceSamples(StreamingDecoder& dec, uint64_t samples) {
    std::vector<float> zeros(4800, 0.0f);
    while (samples > 0) {
        const size_t n = static_cast<size_t>(
            std::min<uint64_t>(samples, static_cast<uint64_t>(zeros.size())));
        dec.feedAudio(zeros.data(), n);
        samples -= n;
    }
}

void feedAndProcessSilenceSamples(StreamingDecoder& dec, uint64_t samples) {
    std::vector<float> zeros(4800, 0.0f);
    while (samples > 0) {
        const size_t n = static_cast<size_t>(
            std::min<uint64_t>(samples, static_cast<uint64_t>(zeros.size())));
        dec.feedAudio(zeros.data(), n);
        dec.processBuffer();
        samples -= n;
    }
}

constexpr uint64_t kAnchoredBackstopWindowSamples =
    48ull * (12000ull + 1410ull + 1200ull);

// ============================================================================
// TEST (A): never arm a burst group from a TRUNCATED group-start frame.
// ============================================================================
// Both stations are at the SAME rung (QPSK R3/4) — the geometry is CORRECT, so this
// isolates the alignment defect from the stale-constellation defect (B). The decoder
// starts LATCHED at a SHORT cw (so checkIfReadyToDecode releases the frame after only
// the short count) and the requirement is grown in the window between the readiness
// check and the decode — exactly what a deferred profile apply or a GUI-thread
// setFixedFrameCodewords does in production, where the two resolves are separated
// by one processBuffer iteration.
BurstResult runTruncationTrial() {

    // cw16 (the wide coherent rung) on the wire, cw4 latched at the receiver. The
    // gap has to be BIG for a reason that is itself informative: the full-anchor
    // search only declares sync once ~2.5 s of audio sits past the group start, so
    // `available` at the readiness check is already ~1.3 s. Only a frame LONGER than
    // that slack can be truncated — which is also why this defect shows up on the
    // widest rungs, exactly where a group crater costs the most airtime.
    constexpr int kGroup = 3;
    constexpr int kCw = 16;

    StreamingEncoder enc;
    enc.setMode(protocol::WaveformMode::OFDM_CHIRP);
    enc.setOFDMConfig(ofdmGeometry(Modulation::QPSK, CodeRate::R3_4));
    enc.setDataMode(Modulation::QPSK, CodeRate::R3_4);
    enc.setFixedFrameCodewords(kCw);
    enc.setBurstGroupSize(kGroup);
    enc.setBurstDescriptorEnabled(false);

    const auto frames = makeGroupFrames(kGroup, CodeRate::R3_4, kCw);
    const auto audio = withSilence(enc.encodeBurstLight(
        frames, BurstAnchorOptions{/*force_full_group_start=*/true}));

    StreamingDecoder dec;
    dec.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                             ofdmGeometry(Modulation::QPSK, CodeRate::R3_4),
                             Modulation::QPSK, CodeRate::R3_4);
    dec.setFixedFrameCodewords(4);   // STALE latch: readiness gates on the short count
    dec.setBurstGroupSize(kGroup);
    dec.applyPendingConfigForTesting();
    // NOTE: deliberately NOT expectFullOFDMAnchorOnce(). That arms the 2.5 s
    // CHIRP_MAX_SEARCH window, so sync is only declared once ~2.5 s of audio sits
    // past the group start — `available` is then far larger than any frame and NO
    // requirement growth can truncate. The connected light-LTS DATA-sync fallback is
    // both the tight-`available` path AND the path this bug actually travels (the
    // receiver missed the full dual-chirp anchor and fell back to DATA sync).

    BurstResult r;
    size_t fed = 0;
    dec.setBurstGroupCallback([&](uint16_t, const std::vector<Bytes>& got, bool all_ok,
                                  float, uint16_t mask, uint8_t gsize, bool) {
        if (r.fired) return;
        r.fired = true;
        r.frame_mask = mask;
        r.all_ok = all_ok;
        r.group_size = gsize;
        r.samples_at_callback = fed;
        r.air_remaining_at_callback = dec.burstAirSamplesRemaining();
        for (const auto& want : frames) {
            for (const auto& g : got) {
                if (sameLogicalDataFrame(g, want)) { ++r.frames_recovered; break; }
            }
        }
    });

    // Small chunks so `available` at the moment the readiness check passes is only
    // just above the STALE requirement — the tight window the guard must survive.
    constexpr size_t kChunk = 1200;
    bool bumped = false;
    for (size_t pos = 0; pos < audio.size() && !r.fired; pos += kChunk) {
        const size_t len = std::min(kChunk, audio.size() - pos);
        dec.feedAudio(audio.data() + pos, len);
        fed += len;
        dec.processBuffer();
        // THE STAGING: the readiness check has just passed at the cw4 length. Grow
        // the requirement before the decode runs. `available` is now ~cw4's frame
        // length while the decode will ask for cw8's (~0.8 s more audio), so
        // frame_len = min(frame_len, available) truncates unless the guard holds.
        if (!bumped && dec.stateForTesting() == DecoderState::DECODING) {
            dec.setFixedFrameCodewords(kCw);
            bumped = true;
        }
    }
    EXPECT(bumped);  // the staging must actually have happened
    r.truncated_holds = dec.truncatedBurstHoldsForTesting();
    r.truncation_hold_active = dec.truncationHoldActiveForTesting();
    return r;
}

// ============================================================================
// TEST (B): a MISSED descriptor is sliced with the LATCHED geometry.
// ============================================================================
// The receiver misses the BURST_HEADER anchor of a group
// (setBurstDescriptorEnabled(false) is exactly "the descriptor was missed" from the
// decoder's point of view). After a rung switch (B: QPSK R3/4 cw8 latched, QPSK R1/4
// cw4 on the wire) the group is lost to ARQ; with the wire still at the latched rung
// (C, D) the group decodes 5/5.
struct MissedDescriptorSpec {
    Modulation wire_mod;    CodeRate wire_rate;    int wire_cw;
    Modulation latch_mod;   CodeRate latch_rate;   int latch_cw;
};

BurstResult runMissedDescriptorTrial(const MissedDescriptorSpec& spec) {
    constexpr int kGroup = 5;

    StreamingEncoder enc;
    enc.setMode(protocol::WaveformMode::OFDM_CHIRP);
    enc.setOFDMConfig(ofdmGeometry(spec.wire_mod, spec.wire_rate));
    enc.setDataMode(spec.wire_mod, spec.wire_rate);
    enc.setFixedFrameCodewords(spec.wire_cw);
    enc.setBurstGroupSize(kGroup);
    enc.setBurstDescriptorEnabled(false);   // <- THE MISSED DESCRIPTOR

    const auto frames = makeGroupFrames(kGroup, spec.wire_rate, spec.wire_cw);
    const auto audio = withSilence(enc.encodeBurstLight(
        frames, BurstAnchorOptions{/*force_full_group_start=*/true}));

    StreamingDecoder dec;
    dec.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                             ofdmGeometry(spec.latch_mod, spec.latch_rate),
                             spec.latch_mod, spec.latch_rate);
    dec.setFixedFrameCodewords(spec.latch_cw);
    dec.setBurstGroupSize(kGroup);
    dec.applyPendingConfigForTesting();
    dec.expectFullOFDMAnchorOnce();

    BurstResult r;
    dec.setBurstOutcomeUnknownCallback([&]() { ++r.unknown_outcomes; });
    size_t fed = 0;
    dec.setAnchoredBurstNoGroupCallback([&](bool payload_seen) {
        ++r.backstop_callbacks;
        r.backstop_payload_seen = payload_seen;
        r.group_before_backstop = r.fired;
        r.backstop_fed = fed;
    });
    dec.setBurstGroupCallback([&](uint16_t, const std::vector<Bytes>& got, bool all_ok,
                                  float, uint16_t mask, uint8_t gsize, bool) {
        if (r.fired) return;
        r.fired = true;
        r.frame_mask = mask;
        r.all_ok = all_ok;
        r.group_size = gsize;
        r.samples_at_callback = fed;
        r.air_remaining_at_callback = dec.burstAirSamplesRemaining();
        for (const auto& want : frames) {
            for (const auto& g : got) {
                if (sameLogicalDataFrame(g, want)) { ++r.frames_recovered; break; }
            }
        }
    });

    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size() && !r.fired; pos += kChunk) {
        const size_t len = std::min(kChunk, audio.size() - pos);
        dec.feedAudio(audio.data() + pos, len);
        fed += len;
        dec.processBuffer();
        if (dec.anchoredBurstBackstopArmedForTesting()) {
            r.backstop_arm_abs =
                dec.anchoredBurstBackstopArmAbsForTesting();
        }
    }
    r.truncated_holds = dec.truncatedBurstHoldsForTesting();
    r.truncation_hold_active = dec.truncationHoldActiveForTesting();
    return r;
}

// ============================================================================
// TEST (E): a sign-only marker is not enough to manufacture a burst group.
// ============================================================================
// A standalone repair can carry a full OFDM anchor. If noise rotates the LTS sign,
// it looks exactly like a group marker even though no descriptor preceded it and no
// continuation member follows it. The historical path filled the declared remainder
// from trailing silence and emitted a synthetic 0/N group callback. Keep the marked
// LTS but erase frame 1's data symbols to reproduce that exact 0/N shape. The paired
// arm sends the real second member, whose CRC-valid physical-tail flag proves the
// group's exact geometry. Process-valid soft grids alone are deliberately not proof:
// a stale frame stride can slice one long member into several plausible short ones.
MarkerProvenanceResult runMarkerProvenanceTrial(bool include_second_member,
                                                bool corrupt_tail = false) {
    constexpr int kGroup = 2;
    constexpr int kCw = 4;

    StreamingEncoder enc;
    enc.setMode(protocol::WaveformMode::OFDM_CHIRP);
    enc.setOFDMConfig(ofdmGeometry(Modulation::QPSK, CodeRate::R1_4));
    enc.setDataMode(Modulation::QPSK, CodeRate::R1_4);
    enc.setFixedFrameCodewords(kCw);
    enc.setBurstGroupSize(kGroup);
    enc.setBurstDescriptorEnabled(false);  // marker has no descriptor provenance

    const auto frames = makeGroupFrames(kGroup, CodeRate::R1_4, kCw);
    auto burst = enc.encodeBurstLight(
        frames, BurstAnchorOptions{/*force_full_group_start=*/true});
    EXPECT(!burst.empty());

    // The second member is exactly one light [LTS + data] block. Therefore the
    // prefix before it is the complete marked first member, including its full
    // chirp anchor. This derives the cut from production's own waveform geometry.
    const size_t member_samples = static_cast<size_t>(
        enc.getWaveform()->getMinSamplesForCWCount(kCw));
    EXPECT(burst.size() > member_samples);
    const size_t first_member_samples = burst.size() - member_samples;

    if (!include_second_member) {
        burst.resize(first_member_samples);
        // Preserve the full preamble (and its negated first LTS marker), but erase
        // all data symbols. Before the provenance gate this finalized as 0/2 once
        // the following silence was sliced as the missing member.
        const size_t full_preamble_samples = enc.getWaveform()->generatePreamble().size();
        EXPECT(full_preamble_samples < burst.size());
        std::fill(burst.begin() + static_cast<std::ptrdiff_t>(full_preamble_samples),
                  burst.end(), 0.0f);
    } else if (corrupt_tail) {
        // Preserve the second member's LTS and signal energy, but replace every
        // payload sample with deterministic broadband noise. Demodulation remains
        // substantive while LDPC/CRC rejects the DATA, so its tail flag is
        // unavailable. Reaching configured N=2 must abandon the still-unproven
        // candidate without publishing an ACK-driving callback.
        const size_t light_preamble_samples =
            enc.getWaveform()->generateDataPreamble().size();
        const size_t tail_data_start = first_member_samples + light_preamble_samples;
        EXPECT(tail_data_start < burst.size());
        uint32_t noise_state = 0xD15EA5Eu;
        for (size_t i = tail_data_start; i < burst.size(); ++i) {
            noise_state = noise_state * 1664525u + 1013904223u;
            burst[i] = (noise_state & 0x80000000u) ? 0.10f : -0.10f;
        }
    }

    const auto audio = withSilence(burst);

    StreamingDecoder dec;
    dec.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                             ofdmGeometry(Modulation::QPSK, CodeRate::R1_4),
                             Modulation::QPSK, CodeRate::R1_4);
    dec.setFixedFrameCodewords(kCw);
    dec.setBurstGroupSize(kGroup);
    dec.applyPendingConfigForTesting();
    dec.expectFullOFDMAnchorOnce();

    MarkerProvenanceResult r;
    dec.setBurstOutcomeUnknownCallback([&]() { ++r.unknown_outcomes; });
    dec.setBurstGroupCallback([&](uint16_t, const std::vector<Bytes>& got, bool all_ok,
                                  float, uint16_t mask, uint8_t gsize,
                                  bool geometry_proven) {
        ++r.callbacks;
        r.frame_mask = mask;
        r.all_ok = all_ok;
        r.geometry_proven = geometry_proven;
        r.group_size = gsize;
        for (const auto& want : frames) {
            for (const auto& actual : got) {
                if (sameLogicalDataFrame(actual, want)) {
                    ++r.frames_recovered;
                    break;
                }
            }
        }
    });

    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size(); pos += kChunk) {
        const size_t len = std::min(kChunk, audio.size() - pos);
        dec.feedAudio(audio.data() + pos, len);
        dec.processBuffer();
    }
    return r;
}

// A missed descriptor leaves the receiver on its configured fallback group size.
// The wire may legitimately be shorter (the sender only had four ARQ frames left),
// and the last independently-decodable DATA frame carries a CRC-protected physical
// tail marker. Production fixed_default_04 demonstrated the pre-fix failure exactly:
// all four real frames decoded, then the accumulator sliced two blocks of silence to
// satisfy stale fallback N=6 and reported a delayed 4/6 partial group. The tail is
// stronger evidence than guessed geometry, so it must finalize the collected 4/4
// immediately. The decode counter also pins the early-decode cache alignment: frames
// 2..4 are decoded as they arrive and must not be decoded a second time at finalize.
PhysicalTailGroupResult runMissedDescriptorPhysicalTailTrial(bool corrupt_tail = false) {
    constexpr int kWireGroup = 4;
    constexpr int kFallbackGroup = 6;
    constexpr int kCw = 4;

    StreamingEncoder enc;
    enc.setMode(protocol::WaveformMode::OFDM_CHIRP);
    enc.setOFDMConfig(ofdmGeometry(Modulation::QPSK, CodeRate::R1_4));
    enc.setDataMode(Modulation::QPSK, CodeRate::R1_4);
    enc.setFixedFrameCodewords(kCw);
    enc.setBurstGroupSize(kWireGroup);
    enc.setBurstDescriptorEnabled(false);  // receiver must use stale fallback geometry

    const auto frames = makeGroupFrames(kWireGroup, CodeRate::R1_4, kCw);
    auto burst = enc.encodeBurstLight(
        frames, BurstAnchorOptions{/*force_full_group_start=*/true});
    EXPECT(!burst.empty());
    if (corrupt_tail) {
        const size_t member_samples = static_cast<size_t>(
            enc.getWaveform()->getMinSamplesForCWCount(kCw));
        const size_t light_preamble_samples =
            enc.getWaveform()->generateDataPreamble().size();
        EXPECT(burst.size() > member_samples);
        const size_t tail_data_start =
            burst.size() - member_samples + light_preamble_samples;
        EXPECT(tail_data_start < burst.size());
        uint32_t noise_state = 0x51A1E123u;
        for (size_t i = tail_data_start; i < burst.size(); ++i) {
            noise_state = noise_state * 1664525u + 1013904223u;
            burst[i] = (noise_state & 0x80000000u) ? 0.10f : -0.10f;
        }
    }
    const auto audio = withSilence(burst);

    StreamingDecoder dec;
    dec.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                             ofdmGeometry(Modulation::QPSK, CodeRate::R1_4),
                             Modulation::QPSK, CodeRate::R1_4);
    dec.setFixedFrameCodewords(kCw);
    dec.setBurstGroupSize(kFallbackGroup);
    dec.applyPendingConfigForTesting();
    dec.expectFullOFDMAnchorOnce();

    auto& profile = ultra::timing::globalDecoderProfile();
    profile.reset();

    PhysicalTailGroupResult r;
    r.physical_end_sample = 48000 + burst.size();  // withSilence() lead-in
    size_t fed = 0;
    dec.setBurstOutcomeUnknownCallback([&]() { ++r.unknown_outcomes; });
    dec.setBurstGroupCallback([&](uint16_t, const std::vector<Bytes>& got, bool all_ok,
                                  float, uint16_t mask, uint8_t gsize,
                                  bool geometry_proven) {
        ++r.callbacks;
        r.frame_mask = mask;
        r.all_ok = all_ok;
        r.geometry_proven = geometry_proven;
        r.group_size = gsize;
        r.samples_at_callback = fed;
        for (const auto& want : frames) {
            for (const auto& actual : got) {
                if (sameLogicalDataFrame(actual, want)) {
                    ++r.frames_recovered;
                    break;
                }
            }
        }
    });

    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size() && r.callbacks == 0; pos += kChunk) {
        const size_t len = std::min(kChunk, audio.size() - pos);
        dec.feedAudio(audio.data() + pos, len);
        fed += len;
        dec.processBuffer();
    }
    r.fixed_decode_calls =
        profile.decode_fixed_frame_total.count.load(std::memory_order_relaxed);
    return r;
}

// A full anchor is also the normal wire shape for a singleton repair. It need
// not carry FINAL, and its ARQ timeout is shorter than the conservative unknown-
// burst ceiling. A successful classic decode at that same anchor must therefore
// clear the provisional gate before the protocol callback runs.
StandaloneGateResult runStandaloneNonFinalGateTrial() {
    constexpr int kCw = 4;

    auto frame = v2::makeFixedDataFrame(
        "ALPHA", "BRAVO", 41, Bytes(20, 0x5A), CodeRate::R1_4, kCw);
    EXPECT((frame.flags & v2::Flags::FINAL) == 0);
    const Bytes serialized = frame.serialize();

    StreamingEncoder enc;
    enc.setMode(protocol::WaveformMode::OFDM_CHIRP);
    enc.setOFDMConfig(ofdmGeometry(Modulation::QPSK, CodeRate::R1_4));
    enc.setDataMode(Modulation::QPSK, CodeRate::R1_4);
    enc.setFixedFrameCodewords(kCw);
    const auto audio = withSilence(enc.encodeFrame(serialized));

    StreamingDecoder dec;
    dec.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                             ofdmGeometry(Modulation::QPSK, CodeRate::R1_4),
                             Modulation::QPSK, CodeRate::R1_4);
    dec.setFixedFrameCodewords(kCw);
    dec.applyPendingConfigForTesting();
    dec.expectFullOFDMAnchorOnce();

    StandaloneGateResult r;
    dec.setAnchoredBurstNoGroupCallback([&](bool payload_seen) {
        ++r.backstop_callbacks;
        r.backstop_payload_seen = payload_seen;
    });
    dec.setFrameCallback([&](const DecodeResult& got) {
        if (!got.success || got.frame_data != serialized) return;
        ++r.callbacks;
        r.physical_complete = got.physical_turn_complete;
        r.air_remaining_at_callback = dec.burstAirSamplesRemaining();
    });

    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size() && r.callbacks == 0; pos += kChunk) {
        const size_t len = std::min(kChunk, audio.size() - pos);
        dec.feedAudio(audio.data() + pos, len);
        dec.processBuffer();
    }
    // A successful singleton is the completed physical turn.  Its accepted
    // anchor must not manufacture an ANCHORED-BURST backstop callback later.
    feedAndProcessSilenceSamples(
        dec, kAnchoredBackstopWindowSamples + 4800);
    return r;
}

// Reproduce the collision's decoder shape without relying on ARQ: accept one
// expected full anchor, make that frame's body unreadable, then append a valid
// light DATA member. The later callback must still see the original air gate.
StandaloneGateResult runLaterLightFallbackGateTrial(bool physical_tail) {
    constexpr int kCw = 4;
    auto head = v2::makeFixedDataFrame(
        "ALPHA", "BRAVO", 50, Bytes(20, 0x71), CodeRate::R1_4, kCw);
    auto later = v2::makeFixedDataFrame(
        "ALPHA", "BRAVO", 51, Bytes(20, 0x72), CodeRate::R1_4, kCw);
    if (physical_tail) {
        later.flags |= v2::Flags::PHYSICAL_BURST_END;
    }
    const Bytes later_serialized = later.serialize();

    StreamingEncoder enc;
    enc.setMode(protocol::WaveformMode::OFDM_CHIRP);
    enc.setOFDMConfig(ofdmGeometry(Modulation::QPSK, CodeRate::R1_4));
    enc.setDataMode(Modulation::QPSK, CodeRate::R1_4);
    enc.setFixedFrameCodewords(kCw);
    auto failed_head = enc.encodeFrame(head.serialize());
    const size_t preamble_samples = enc.getWaveform()->generatePreamble().size();
    EXPECT(preamble_samples < failed_head.size());
    std::fill(failed_head.begin() + static_cast<std::ptrdiff_t>(preamble_samples),
              failed_head.end(), 0.0f);
    const auto light_later = enc.encodeFrameLight(later_serialized);
    failed_head.insert(failed_head.end(), light_later.begin(), light_later.end());
    const auto audio = withSilence(failed_head);

    StreamingDecoder dec;
    dec.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                             ofdmGeometry(Modulation::QPSK, CodeRate::R1_4),
                             Modulation::QPSK, CodeRate::R1_4);
    dec.setFixedFrameCodewords(kCw);
    dec.applyPendingConfigForTesting();
    dec.expectFullOFDMAnchorOnce();

    StandaloneGateResult r;
    dec.setAnchoredBurstNoGroupCallback([&](bool payload_seen) {
        ++r.backstop_callbacks;
        r.backstop_payload_seen = payload_seen;
    });
    dec.setFrameCallback([&](const DecodeResult& got) {
        if (!got.success || got.frame_data != later_serialized) return;
        ++r.callbacks;
        r.physical_complete = got.physical_turn_complete;
        r.air_remaining_at_callback = dec.burstAirSamplesRemaining();
    });
    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size() && r.callbacks == 0; pos += kChunk) {
        const size_t len = std::min(kChunk, audio.size() - pos);
        dec.feedAudio(audio.data() + pos, len);
        dec.processBuffer();
    }
    if (r.air_remaining_at_callback > 0) {
        feedSilenceSamples(dec, r.air_remaining_at_callback - 1);
        r.one_sample_before_deadline = dec.burstAirSamplesRemaining();
        feedSilenceSamples(dec, 1);
        r.at_deadline = dec.burstAirSamplesRemaining();
    }
    // An unmarked later member retains the recovery backstop. A CRC-protected
    // physical tail clears it and authorizes the immediate cumulative ACK path.
    feedAndProcessSilenceSamples(
        dec, kAnchoredBackstopWindowSamples + 4800);
    return r;
}

// A detected expected anchor with an unreadable body is the precondition for
// later light duplicates taking the classic callback path. Pin both the initial
// provisional arm and its reset lifecycle with a real chirp/LTS encode.
// Frame-structure acquisition (the production group-start search) locks on ANY
// frame's LTS pair: after a fade takes a group's head, on a member in mid-burst. Only a dual chirp
// proves a STANDALONE frame at the anchor (a single OFDM frame always goes out behind one), so a
// member decoded at a structure anchor must keep the physical air gate - no immediate ACK - and the
// burst's last frame, stamped PHYSICAL_BURST_END, ends the turn. GUI ITU Good 5 dB seed 44: the lock
// landed on the third of four frames and its ACK keyed 2.3 s before the sender's key-down.
struct StructureMemberResult {
    int member_callbacks = 0;
    bool member_turn_complete = true;
    uint64_t member_air_remaining = 0;
    int tail_callbacks = 0;
    bool tail_turn_complete = false;
};

StructureMemberResult runStructureMemberAnchorTrial() {
    constexpr int kGroup = 4;
    constexpr int kCw = 4;
    ModemConfig geom = presets::balanced();  // production: MEDIUM CP
    geom.modulation = Modulation::QPSK;
    geom.code_rate = CodeRate::R1_2;
    geom.use_pilots = true;
    geom.pilot_spacing =
        ofdm_link_adaptation::recommendedPilotSpacing(Modulation::QPSK, CodeRate::R1_2);

    StreamingEncoder enc;
    enc.setMode(protocol::WaveformMode::OFDM_CHIRP);
    enc.setOFDMConfig(geom);
    enc.setDataMode(Modulation::QPSK, CodeRate::R1_2);
    enc.setFixedFrameCodewords(kCw);
    const auto frames = makeGroupFrames(kGroup, CodeRate::R1_2, kCw);
    auto burst = enc.encodeBurstLight(
        frames, BurstAnchorOptions{/*force_full_group_start=*/false});
    const size_t member_samples = static_cast<size_t>(
        enc.getWaveform()->getMinSamplesForCWCount(kCw));
    EXPECT(burst.size() > 2 * member_samples);
    // The fade: the descriptor and the first two members never arrive.
    std::fill(burst.begin(), burst.end() - static_cast<std::ptrdiff_t>(2 * member_samples), 0.0f);
    auto audio = withSilence(burst);
    // A receiver's own noise floor, 30 dB under the burst (deterministic).
    double power = 0.0;
    for (size_t i = audio.size() - 2 * member_samples - 192000; i < audio.size() - 192000; ++i) {
        power += static_cast<double>(audio[i]) * audio[i];
    }
    const float sigma = static_cast<float>(
        std::sqrt(power / static_cast<double>(2 * member_samples)) * 0.0316);
    uint64_t state = 0x5EEDu;
    for (auto& x : audio) {
        float sum = 0.0f;  // Irwin-Hall(12) - 6: unit variance
        for (int k = 0; k < 12; ++k) {
            state = state * 6364136223846793005ull + 1442695040888963407ull;
            sum += static_cast<float>(state >> 40) / 16777216.0f;
        }
        x += sigma * (sum - 6.0f);
    }

    StreamingDecoder dec;
    dec.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, geom, Modulation::QPSK,
                             CodeRate::R1_2);
    dec.setFixedFrameCodewords(kCw);
    dec.applyPendingConfigForTesting();
    dec.expectFullOFDMAnchorOnce();

    StructureMemberResult r;
    dec.setFrameCallback([&](const DecodeResult& got) {
        if (!got.success) return;
        if (sameLogicalDataFrame(got.frame_data, frames[2])) {
            ++r.member_callbacks;
            r.member_turn_complete = got.physical_turn_complete;
            r.member_air_remaining = dec.burstAirSamplesRemaining();
        } else if (sameLogicalDataFrame(got.frame_data, frames[3])) {
            ++r.tail_callbacks;
            r.tail_turn_complete = got.physical_turn_complete;
        }
    });
    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size(); pos += kChunk) {
        const size_t len = std::min(kChunk, audio.size() - pos);
        dec.feedAudio(audio.data() + pos, len);
        dec.processBuffer();
    }
    return r;
}

// BUG-REACQUIRE-REARMS-AIR-CEILING: a member that says which of its turn's frames it is (a session's
// compact frame, INV-OFDM-FRAME-001) sets the air gate to the turn's end. A later member that fades
// makes the warm cadence give up; the group-start search re-finds the burst on a member and arms the
// descriptorless ceiling (~12 s) from there - it threw the known end away, and the ACK for the turn
// waited for that ceiling (TNC Good 5 dB seed 44: held 11.4 s, then dropped; the sender resent all 8
// frames at its timeout). A half-duplex peer starts no group before its own turn ends, so that
// anchor is a member of the known turn: the gate ends no later than the turn.
struct ReacquiredMemberResult {
    int members_decoded = 0;
    int position_members = 0;      // decoded members that carried their position
    uint64_t burst_end_abs = 0;    // where the turn's audio ends
    uint64_t worst_gate_end = 0;   // the latest gate end seen at any member's decode after the fade
    int decodes_after_fade = 0;
    bool turn_completed = false;
};

ReacquiredMemberResult runReacquiredMemberKeepsKnownEndTrial() {
    constexpr int kGroup = 6;
    constexpr int kCw = 4;
    constexpr int kFadedMember = 3;
    const Modulation mod = Modulation::QPSK;
    const CodeRate rate = CodeRate::R1_2;
    ModemConfig geom = presets::balanced();
    geom.modulation = mod;
    geom.code_rate = rate;
    geom.use_pilots = true;
    geom.pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(mod, rate);

    const size_t capacity = v2::ofdmSessionPayloadCapacity(rate, kCw);
    std::vector<Bytes> frames;
    for (int i = 0; i < kGroup; ++i) {
        Bytes payload(capacity, static_cast<uint8_t>(0x30 + i));
        auto f = v2::makeFixedDataFrame("ALPHA", "BRAVO", static_cast<uint16_t>(200 + i), payload,
                                        rate, kCw, capacity);
        f.flags = static_cast<uint8_t>(v2::Flags::VERSION_V2 |
                                       (i + 1 < kGroup ? v2::Flags::MORE_FRAG : v2::Flags::FINAL));
        frames.push_back(f.serialize());
    }
    StreamingEncoder enc;
    enc.setMode(protocol::WaveformMode::OFDM_CHIRP);
    enc.setOFDMConfig(geom);
    enc.setDataMode(mod, rate);
    enc.setFixedFrameCodewords(kCw);
    enc.setOfdmCompactFrames(true);
    auto burst = enc.encodeBurstLight(frames, BurstAnchorOptions{/*force_full_group_start=*/false});
    const size_t member = static_cast<size_t>(enc.getWaveform()->getMinSamplesForCWCount(kCw));
    EXPECT(burst.size() > static_cast<size_t>(kGroup) * member);
    // Member k occupies [size - (kGroup - k) * member, size - (kGroup - k - 1) * member).
    auto memberStart = [&](int k) {
        return burst.size() - static_cast<size_t>(kGroup - k) * member;
    };
    // The fade: the descriptor and the first member never arrive, and later member 3 is lost.
    std::fill(burst.begin(), burst.begin() + static_cast<std::ptrdiff_t>(memberStart(1)), 0.0f);
    std::fill(burst.begin() + static_cast<std::ptrdiff_t>(memberStart(kFadedMember)),
              burst.begin() + static_cast<std::ptrdiff_t>(memberStart(kFadedMember + 1)), 0.0f);
    auto audio = withSilence(burst);
    const size_t lead = 48000;  // withSilence's lead-in
    // A receiver's own noise floor, 30 dB under the members (deterministic).
    double power = 0.0;
    for (size_t i = lead + memberStart(kGroup - 1); i < lead + burst.size(); ++i) {
        power += static_cast<double>(audio[i]) * audio[i];
    }
    const float sigma = static_cast<float>(std::sqrt(power / static_cast<double>(member)) * 0.0316);
    uint64_t state = 0xFADEu;
    for (auto& x : audio) {
        float sum = 0.0f;  // Irwin-Hall(12) - 6: unit variance
        for (int k = 0; k < 12; ++k) {
            state = state * 6364136223846793005ull + 1442695040888963407ull;
            sum += static_cast<float>(state >> 40) / 16777216.0f;
        }
        x += sigma * (sum - 6.0f);
    }

    StreamingDecoder dec;
    dec.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, geom, mod, rate);
    dec.setFixedFrameCodewords(kCw);
    dec.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    dec.applyPendingConfigForTesting();
    dec.expectFullOFDMAnchorOnce();

    ReacquiredMemberResult r;
    r.burst_end_abs = lead + burst.size();
    const uint64_t fade_end_abs = lead + memberStart(kFadedMember + 1);
    uint64_t fed = 0;
    dec.setFrameCallback([&](const DecodeResult& got) {
        if (!got.success || !v2::isDataFrame(got.frame_type)) return;
        ++r.members_decoded;
        if (got.physical_count > 0) ++r.position_members;
        if (got.physical_turn_complete) r.turn_completed = true;
        if (fed > fade_end_abs) {
            ++r.decodes_after_fade;
            const uint64_t rem = dec.burstAirSamplesRemaining();
            if (rem > 0) r.worst_gate_end = std::max(r.worst_gate_end, fed + rem);
        }
    });
    // The gate between decodes too: what an ACK would have been held by at any instant after the fade.
    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size(); pos += kChunk) {
        const size_t len = std::min(kChunk, audio.size() - pos);
        dec.feedAudio(audio.data() + pos, len);
        fed = pos + len;
        dec.processBuffer();
        if (fed > fade_end_abs) {
            const uint64_t rem = dec.burstAirSamplesRemaining();
            if (rem > 0) r.worst_gate_end = std::max(r.worst_gate_end, fed + rem);
        }
    }
    return r;
}

// BUG-HINT-REPLAYS-DECODED-BURST: a group that starts with a full chirp anchor and is
// acquired by frame structure (the production default) must not be decoded a SECOND time when the
// dual-listen MC-DPSK decoder's chirp lock on the same anchor arrived after the group was
// delivered: the hint's "already decoded" test read only the search floor, which the burst path
// does not advance. GUI ITU Good 8 dB seed 64: one 4-frame group delivered twice 80 ms apart (two
// ACKs, the outcome counted twice); TNC Good 10 dB: the duplicate's ACK overlapped the sender's
// next group, which was lost. A hint inside a delivered group's span is consumed.
struct HintReplayResult {
    int group_callbacks = 0;
    bool hint_sent = false;
    bool reentered_delivered_audio = false;  // a burst re-armed inside the delivered group's air
    int64_t implied_anchor_abs = -1;          // fed - msSinceLastAnchor at delivery, in samples
};

HintReplayResult runHintAfterDeliveredGroupTrial(bool send_hint, bool full_group_start) {
    constexpr int kGroup = 4;
    constexpr int kCw = 4;
    ModemConfig geom = presets::balanced();
    geom.modulation = Modulation::QPSK;
    geom.code_rate = CodeRate::R1_2;
    geom.use_pilots = true;
    geom.pilot_spacing =
        ofdm_link_adaptation::recommendedPilotSpacing(Modulation::QPSK, CodeRate::R1_2);

    StreamingEncoder enc;
    enc.setMode(protocol::WaveformMode::OFDM_CHIRP);
    enc.setOFDMConfig(geom);
    enc.setDataMode(Modulation::QPSK, CodeRate::R1_2);
    enc.setFixedFrameCodewords(kCw);
    enc.setBurstGroupSize(kGroup);
    enc.setBurstDescriptorEnabled(true);
    enc.setBurstDescriptorIdentity("ALPHA", "BRAVO");
    auto frames = makeGroupFrames(kGroup, CodeRate::R1_2, kCw);
    {
        auto tail = v2::DataFrame::deserialize(frames.back());
        EXPECT(tail.has_value());
        if (tail) {
            tail->flags |= v2::Flags::PHYSICAL_BURST_END;
            frames.back() = tail->serialize();
        }
    }
    const auto burst = enc.encodeBurstLight(
        frames, BurstAnchorOptions{full_group_start});
    const auto audio = withSilence(burst);
    constexpr size_t kLead = 48000;  // withSilence's lead-in: the anchor's first chirp starts here

    StreamingDecoder dec;
    dec.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, geom, Modulation::QPSK,
                             CodeRate::R1_2);
    dec.setFixedFrameCodewords(kCw);
    dec.setBurstGroupSize(kGroup);
    dec.applyPendingConfigForTesting();

    HintReplayResult r;
    size_t fed = 0;
    dec.setBurstGroupCallback([&](uint16_t, const std::vector<Bytes>&, bool, float, uint16_t,
                                  uint8_t, bool) {
        if (++r.group_callbacks == 1) {
            const int64_t since = dec.msSinceLastAnchor();
            if (since >= 0) r.implied_anchor_abs = static_cast<int64_t>(fed) - since * 48;
        }
    });
    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size(); pos += kChunk) {
        const size_t len = std::min(kChunk, audio.size() - pos);
        dec.feedAudio(audio.data() + pos, len);
        fed += len;
        dec.processBuffer();
        if (send_hint && !r.hint_sent && r.group_callbacks == 1) {
            // The MC-DPSK decoder's lock on the anchor's dual chirp (training after the two
            // 28800-sample chirps), reported late as in the logs.
            // The floor alone must not be what drops it: the burst path does not advance it.
            dec.clearSearchFloorForTesting();
            const size_t training_abs = kLead + 57600;
            dec.noteExternalChirpAnchor(fed - training_abs);
            r.hint_sent = true;
        } else if (r.hint_sent) {
            const uint64_t start = dec.burstDataStartAbsForTesting();
            if (start != 0 && start < kLead + burst.size()) r.reentered_delivered_audio = true;
        }
    }
    return r;
}

FailedAnchorGateResult runFailedAnchorResetGateTrial() {
    constexpr int kCw = 4;
    auto frame = v2::makeFixedDataFrame(
        "ALPHA", "BRAVO", 42, Bytes(20, 0x6B), CodeRate::R1_4, kCw);

    StreamingEncoder enc;
    enc.setMode(protocol::WaveformMode::OFDM_CHIRP);
    enc.setOFDMConfig(ofdmGeometry(Modulation::QPSK, CodeRate::R1_4));
    enc.setDataMode(Modulation::QPSK, CodeRate::R1_4);
    enc.setFixedFrameCodewords(kCw);
    auto signal = enc.encodeFrame(frame.serialize());
    const size_t preamble_samples = enc.getWaveform()->generatePreamble().size();
    EXPECT(preamble_samples < signal.size());
    std::fill(signal.begin() + static_cast<std::ptrdiff_t>(preamble_samples),
              signal.end(), 0.0f);
    const auto audio = withSilence(signal);

    StreamingDecoder dec;
    dec.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP,
                             ofdmGeometry(Modulation::QPSK, CodeRate::R1_4),
                             Modulation::QPSK, CodeRate::R1_4);
    dec.setFixedFrameCodewords(kCw);
    dec.applyPendingConfigForTesting();
    dec.expectFullOFDMAnchorOnce();

    FailedAnchorGateResult r;
    dec.setAnchoredBurstNoGroupCallback([&](bool) { ++r.backstop_callbacks; });
    dec.setFrameCallback([&](const DecodeResult&) { ++r.callbacks; });
    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size(); pos += kChunk) {
        const size_t len = std::min(kChunk, audio.size() - pos);
        dec.feedAudio(audio.data() + pos, len);
        dec.processBuffer();
    }
    r.before_reset = dec.burstAirSamplesRemaining();
    feedAndProcessSilenceSamples(
        dec, kAnchoredBackstopWindowSamples + 4800);
    dec.reset(/*reset_doppler_coherence=*/false);
    r.after_reset = dec.burstAirSamplesRemaining();
    return r;
}

void checkProvisionalCeilingCoversWorstPhysicalVector() {
    constexpr Modulation kMod = Modulation::QPSK;
    constexpr CodeRate kRate = CodeRate::R2_3;
    constexpr int kCw = 8;
    size_t group = 1;
    while (group < protocol::connection_policy::kToneBurstAckWindowCapFrames &&
           protocol::connection_policy::wideOFDMBurstAirtimeMs(
               kMod, kRate, group + 1, kCw) <=
               protocol::connection_policy::kMaxBurstAirtimeCeilingMs) {
        ++group;
    }

    StreamingEncoder enc;
    enc.setMode(protocol::WaveformMode::OFDM_CHIRP);
    enc.setOFDMConfig(ofdmGeometry(kMod, kRate));
    enc.setDataMode(kMod, kRate);
    enc.setFixedFrameCodewords(kCw);
    enc.setBurstGroupSize(static_cast<int>(group));
    enc.setBurstDescriptorEnabled(true);
    enc.setBurstDescriptorIdentity("ALPHA", "BRAVO");
    // Worst wire shape: a full BURST_HEADER descriptor followed by another full
    // reliability anchor at the marked DATA group start.
    const auto physical = enc.encodeBurstLight(
        makeGroupFrames(static_cast<int>(group), kRate, kCw),
        BurstAnchorOptions{/*force_full_group_start=*/true});

    const uint64_t training_offset =
        protocol::connection_policy::kWideOFDMFullAnchorExtraSamples;
    EXPECT(physical.size() > training_offset);
    const uint64_t remaining_from_descriptor_training =
        static_cast<uint64_t>(physical.size()) - training_offset;
    const uint64_t provisional_ceiling_samples =
        static_cast<uint64_t>(
            protocol::connection_policy::maxWideOFDMPhysicalTurnAfterAnchorTrainingMs()) *
        protocol::connection_policy::kOFDMSampleRate / 1000u;
    EXPECT(remaining_from_descriptor_training <= provisional_ceiling_samples);
}

void report(const char* name, const BurstResult& r) {
    std::fprintf(stderr,
                 "  %-28s fired=%d mask=0x%02X all_ok=%d group=%u recovered=%d "
                 "samples_at_cb=%zu air_rem=%llu trunc_holds=%u "
                 "hold_active=%d unknown=%d\n",
                 name, r.fired ? 1 : 0, r.frame_mask, r.all_ok ? 1 : 0,
                 static_cast<unsigned>(r.group_size), r.frames_recovered,
                 r.samples_at_callback,
                 static_cast<unsigned long long>(r.air_remaining_at_callback),
                 r.truncated_holds,
                 r.truncation_hold_active ? 1 : 0, r.unknown_outcomes);
}

}  // namespace

// ============================================================================
// TEST (F): a descriptor declaring a codeword count the protocol never sends
// (BUG-DESCRIPTOR-CW-UNBOUNDED). Anyone can transmit (INV-OFFAIR-001): a BURST_HEADER
// with cw_per_frame = 255 sized the next frame at 255 codewords (pending_total_cw_,
// raw), past the decoder's 960000-sample ring: the next group sent without a descriptor
// (missed, or skipped by a steady 500 Hz sender) was lost, 0 of 3 frames (cw 8: 3 of 3).
// Arms: the forged descriptor declares `forged_cw`; then the real burst (QPSK R1/2 cw8)
// with or without its own descriptor. The real group must decode in every arm.
// ============================================================================
struct ForgedDescriptorResult {
    int callbacks = 0;
    int frames_recovered = 0;
    int max_pending_cw = 0;           // the largest frame size the decoder was told to wait for
    uint64_t descriptors_consumed = 0;
};

ForgedDescriptorResult runForgedDescriptorTrial(uint8_t forged_cw, bool real_descriptor) {
    constexpr int kGroup = 3;
    constexpr int kCw = 8;
    const auto geo = ofdmGeometry(Modulation::QPSK, CodeRate::R1_2);
    StreamingEncoder enc;
    enc.setMode(protocol::WaveformMode::OFDM_CHIRP);
    enc.setOFDMConfig(geo);
    enc.setDataMode(Modulation::QPSK, CodeRate::R1_2);
    enc.setFixedFrameCodewords(kCw);
    enc.setBurstGroupSize(kGroup);
    enc.setBurstDescriptorEnabled(true);
    const auto forged = v2::ControlFrame::makeBurstHeader("ALPHA", "BRAVO", 0, kGroup, forged_cw,
                                                          Modulation::QPSK, CodeRate::R1_2, 0);
    std::vector<float> audio(48000, 0.0f);
    const auto forged_air = enc.encodeFrame(forged.serialize());
    audio.insert(audio.end(), forged_air.begin(), forged_air.end());
    audio.resize(audio.size() + 2 * 48000, 0.0f);
    const auto frames = makeGroupFrames(kGroup, CodeRate::R1_2, kCw);
    enc.setBurstDescriptorEnabled(real_descriptor);  // off: the real group's descriptor missed
    const auto burst =
        enc.encodeBurstLight(frames, BurstAnchorOptions{/*force_full_group_start=*/true});
    audio.insert(audio.end(), burst.begin(), burst.end());
    audio.resize(audio.size() + 6 * 48000, 0.0f);

    StreamingDecoder dec;
    dec.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, geo, Modulation::QPSK,
                             CodeRate::R1_2);
    dec.setFixedFrameCodewords(kCw);
    dec.setBurstGroupSize(kGroup);
    dec.applyPendingConfigForTesting();
    ForgedDescriptorResult r;
    dec.setBurstGroupCallback([&](uint16_t, const std::vector<Bytes>& got, bool, float, uint16_t,
                                  uint8_t, bool) {
        ++r.callbacks;
        for (const auto& want : frames) {
            for (const auto& g : got) {
                if (sameLogicalDataFrame(g, want)) {
                    ++r.frames_recovered;
                    break;
                }
            }
        }
    });
    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size(); pos += kChunk) {
        dec.feedAudio(audio.data() + pos, std::min(kChunk, audio.size() - pos));
        dec.processBuffer();
        r.max_pending_cw = std::max(r.max_pending_cw, dec.pendingTotalCodewordsForTesting());
    }
    r.descriptors_consumed = dec.descriptorsConsumedForTesting();
    return r;
}

int main(int argc, char** argv) {
    LogLevel level = LogLevel::ERROR;
    if (const char* env = std::getenv("ULTRA_LOG_LEVEL")) {
        parseLogLevel(env, level);
    }
    setLogLevel(level);

    // Own CTest entry (BurstStructureMemberAnchor): the production structure acquisition. Every
    // other trial here runs the chirp group-start search of a handshake-less receiver (`ultra prx`,
    // the GUI monitor; sync::chirpGroupAcquisition), selected below once per process.
    if (argc > 1 && std::strcmp(argv[1], "--forged-descriptor") == 0) {
        // The production structure acquisition (a session's receiver), not the chirp-only mode.
        for (const bool real_descriptor : {true, false})
        for (const uint8_t cw : {uint8_t{8}, uint8_t{255}}) {
            const ForgedDescriptorResult f = runForgedDescriptorTrial(cw, real_descriptor);
            std::fprintf(stderr, "real group %s descriptor, forged descriptor cw=%u: group callbacks=%d, real frames %d/3, "
                         "descriptors consumed %llu, largest pending frame %d codewords\n",
                         real_descriptor ? "with its" : "WITHOUT its",
                         static_cast<unsigned>(cw), f.callbacks, f.frames_recovered,
                         static_cast<unsigned long long>(f.descriptors_consumed), f.max_pending_cw);
            EXPECT(f.frames_recovered == 3);
        }
        std::fprintf(stderr, "%s: %d failure(s)\n", g_failures == 0 ? "PASS" : "FAIL", g_failures);
        return g_failures == 0 ? 0 : 1;
    }
    const bool structure_member_only =
        argc > 1 && std::strcmp(argv[1], "--structure-member-only") == 0;
    if (!structure_member_only) ultra::sync::preferChirpAcquisitionWithoutHandshake();
    if (structure_member_only) {
        const StructureMemberResult sm = runStructureMemberAnchorTrial();
        std::fprintf(stderr,
                     "structure member anchor: member callbacks=%d turn_complete=%d "
                     "air_remaining=%llu | tail callbacks=%d turn_complete=%d\n",
                     sm.member_callbacks, sm.member_turn_complete ? 1 : 0,
                     static_cast<unsigned long long>(sm.member_air_remaining),
                     sm.tail_callbacks, sm.tail_turn_complete ? 1 : 0);
        EXPECT(sm.member_callbacks == 1);
        EXPECT(!sm.member_turn_complete);
        EXPECT(sm.member_air_remaining > 0);
        EXPECT(sm.tail_callbacks == 1);
        EXPECT(sm.tail_turn_complete);
        const ReacquiredMemberResult rq = runReacquiredMemberKeepsKnownEndTrial();
        const double over_ms =
            (static_cast<double>(rq.worst_gate_end) - static_cast<double>(rq.burst_end_abs)) / 48.0;
        std::fprintf(stderr,
                     "re-acquired member inside a known turn: decoded=%d (with position %d, %d after "
                     "the fade) turn_complete=%d; latest gate end after the fade %+.1f ms past the "
                     "turn's end\n",
                     rq.members_decoded, rq.position_members, rq.decodes_after_fade,
                     rq.turn_completed ? 1 : 0, rq.worst_gate_end ? over_ms : 0.0);
        EXPECT(rq.position_members >= 1);
        EXPECT(rq.decodes_after_fade >= 1);
        // One member's length of slack: the gate's end comes from a member's sync and the stride.
        EXPECT(rq.worst_gate_end == 0 || over_ms <= 100.0);
        // Both wire layouts: the GUI case (the group start carries the dual chirp) and the TNC
        // case (the descriptor ahead of a light group start carries it).
        for (const bool full_start : {true, false}) {
            const HintReplayResult no_hint = runHintAfterDeliveredGroupTrial(false, full_start);
            const HintReplayResult late_hint = runHintAfterDeliveredGroupTrial(true, full_start);
            std::fprintf(stderr,
                         "late chirp hint after a structure-acquired group (%s): groups without "
                         "hint=%d, with hint=%d (hint sent=%d, re-entered delivered audio=%d)\n",
                         full_start ? "chirp at group start" : "chirp on descriptor",
                         no_hint.group_callbacks, late_hint.group_callbacks,
                         late_hint.hint_sent ? 1 : 0, late_hint.reentered_delivered_audio ? 1 : 0);
            EXPECT(no_hint.group_callbacks == 1);
            EXPECT(late_hint.hint_sent);
            EXPECT(late_hint.group_callbacks == 1);
            EXPECT(!late_hint.reentered_delivered_audio);
            // BUG-DROP6-MFSK-UNHEARD: the delivered group's anchor (the descriptor frame, after the
            // first dual chirp at 48000 + 57600) is what the ACK-length cap ages from - never later
            // than it, at most one full anchor + the descriptor frame earlier (+1 ms rounding).
            constexpr int64_t kTrueAnchor = 48000 + 57600;
            std::fprintf(stderr, "  anchor age at delivery implies abs %lld (true %lld)\n",
                         static_cast<long long>(no_hint.implied_anchor_abs),
                         static_cast<long long>(kTrueAnchor));
            EXPECT(no_hint.implied_anchor_abs >= 0);
            EXPECT(no_hint.implied_anchor_abs <= kTrueAnchor + 48);
            EXPECT(no_hint.implied_anchor_abs >= kTrueAnchor - 57600 - 10080 - 48);
        }
        std::fprintf(stderr, "%s\n", g_failures == 0 ? "PASS" : "FAIL");
        return g_failures == 0 ? 0 : 1;
    }

    std::fprintf(stderr, "== (A) truncated group-start frame ==\n");
    const BurstResult a_trial = runTruncationTrial();
    report("A (guard on)", a_trial);

    // (B) A rung switch whose descriptor was missed: wire = QPSK R1/4 cw4, latched =
    // the previous, faster QPSK R3/4 cw8.
    const MissedDescriptorSpec kSwitched{
        Modulation::QPSK, CodeRate::R1_4, 4,
        Modulation::QPSK, CodeRate::R3_4, 8};
    std::fprintf(stderr, "== (B) missed descriptor after a rung switch ==\n");
    const BurstResult b_latched = runMissedDescriptorTrial(kSwitched);
    report("B latched geometry", b_latched);

    // (C) and (D): the wire IS the latched rung, so the group is healthy and must
    // decode 5/5 without its descriptor.
    const MissedDescriptorSpec kSameR34{
        Modulation::QPSK, CodeRate::R3_4, 8,
        Modulation::QPSK, CodeRate::R3_4, 8};
    std::fprintf(stderr, "== (C) missed descriptor, wire == latched QPSK R3/4 ==\n");
    const BurstResult c_declined = runMissedDescriptorTrial(kSameR34);
    report("C same rung R3/4", c_declined);

    const MissedDescriptorSpec kSameR23{
        Modulation::QPSK, CodeRate::R2_3, 8,
        Modulation::QPSK, CodeRate::R2_3, 8};
    std::fprintf(stderr, "== (D) missed descriptor, wire == latched QPSK R2/3 ==\n");
    const BurstResult d_climb = runMissedDescriptorTrial(kSameR23);
    report("D same rung R2/3", d_climb);

    std::fprintf(stderr, "== (E) sign-only marker provenance ==\n");
    const MarkerProvenanceResult e_orphan =
        runMarkerProvenanceTrial(/*include_second_member=*/false);
    const MarkerProvenanceResult e_confirmed =
        runMarkerProvenanceTrial(/*include_second_member=*/true);
    const MarkerProvenanceResult e_stale_fallback =
        runMarkerProvenanceTrial(/*include_second_member=*/true,
                                 /*corrupt_tail=*/true);
    const StandaloneGateResult f_singleton = runStandaloneNonFinalGateTrial();
    const StandaloneGateResult f_later_light =
        runLaterLightFallbackGateTrial(/*physical_tail=*/false);
    const StandaloneGateResult f_later_tail =
        runLaterLightFallbackGateTrial(/*physical_tail=*/true);
    const FailedAnchorGateResult f_failed_anchor = runFailedAnchorResetGateTrial();
    std::fprintf(stderr, "== (G) missed descriptor / CRC physical tail ==\n");
    const PhysicalTailGroupResult g_physical_tail =
        runMissedDescriptorPhysicalTailTrial();
    const PhysicalTailGroupResult g_stale_fallback =
        runMissedDescriptorPhysicalTailTrial(/*corrupt_tail=*/true);
    std::fprintf(stderr,
                 "  G callbacks=%d group=%u mask=0x%02X recovered=%d all_ok=%d "
                 "callback_sample=%zu physical_end=%zu fixed_decodes=%llu\n",
                 g_physical_tail.callbacks,
                 static_cast<unsigned>(g_physical_tail.group_size),
                 g_physical_tail.frame_mask, g_physical_tail.frames_recovered,
                 g_physical_tail.all_ok ? 1 : 0,
                 g_physical_tail.samples_at_callback,
                 g_physical_tail.physical_end_sample,
                 static_cast<unsigned long long>(g_physical_tail.fixed_decode_calls));
    std::fprintf(stderr,
                 "  G stale callbacks=%d group=%u mask=0x%02X recovered=%d all_ok=%d "
                 "geometry=%d callback_sample=%zu physical_end=%zu fixed_decodes=%llu\n",
                 g_stale_fallback.callbacks,
                 static_cast<unsigned>(g_stale_fallback.group_size),
                 g_stale_fallback.frame_mask, g_stale_fallback.frames_recovered,
                 g_stale_fallback.all_ok ? 1 : 0,
                 g_stale_fallback.geometry_proven ? 1 : 0,
                 g_stale_fallback.samples_at_callback,
                 g_stale_fallback.physical_end_sample,
                 static_cast<unsigned long long>(g_stale_fallback.fixed_decode_calls));
    checkProvisionalCeilingCoversWorstPhysicalVector();
    std::fprintf(stderr,
                 "  E orphan callbacks=%d unknown=%d mask=0x%02X recovered=%d; "
                 "confirmed callbacks=%d mask=0x%02X recovered=%d geometry=%d; "
                 "stale-tail callbacks=%d unknown=%d mask=0x%02X recovered=%d geometry=%d\n",
                 e_orphan.callbacks, e_orphan.unknown_outcomes,
                 e_orphan.frame_mask, e_orphan.frames_recovered,
                 e_confirmed.callbacks, e_confirmed.frame_mask,
                 e_confirmed.frames_recovered, e_confirmed.geometry_proven ? 1 : 0,
                 e_stale_fallback.callbacks, e_stale_fallback.unknown_outcomes,
                 e_stale_fallback.frame_mask,
                 e_stale_fallback.frames_recovered,
                 e_stale_fallback.geometry_proven ? 1 : 0);

    // ---- (A) ---------------------------------------------------------------
    // The alignment guard is correctness-critical: it must defer the short slice and
    // recover the complete three-member group.
    EXPECT(a_trial.fired);
    EXPECT(a_trial.truncated_holds > 0);
    EXPECT(a_trial.frames_recovered == 3);
    EXPECT(a_trial.frame_mask == 0x07);
    EXPECT(a_trial.all_ok);

    // ---- (B) ---------------------------------------------------------------
    // A missed descriptor after a rung switch keeps the latched (previous) rung:
    // the group is lost to ARQ.
    EXPECT(b_latched.frames_recovered == 0);

    // ---- (C) and (D): wire == latched ---------------------------------------
    // The group is healthy and must decode 5/5 without its descriptor.
    EXPECT(c_declined.fired);
    EXPECT(c_declined.frames_recovered == 5);
    EXPECT(c_declined.all_ok);
    EXPECT(d_climb.fired);
    EXPECT(d_climb.frames_recovered == 5);
    EXPECT(d_climb.all_ok);

    // ---- (E): marker provenance --------------------------------------------
    // One sign decision plus trailing silence is not a group and must not emit a
    // synthetic 0/N callback/ACK. Neither are several process-valid slices: only
    // decoded descriptor provenance or a CRC-valid physical tail proves geometry.
    EXPECT(e_orphan.callbacks == 0);
    EXPECT(e_orphan.unknown_outcomes == 1);
    EXPECT(e_confirmed.unknown_outcomes == 0);
    EXPECT(e_stale_fallback.unknown_outcomes >= 1);
    EXPECT(e_confirmed.callbacks == 1);
    EXPECT(e_confirmed.group_size == 2);
    EXPECT(e_confirmed.frame_mask == 0x03);
    EXPECT(e_confirmed.frames_recovered == 2);
    EXPECT(e_confirmed.all_ok);
    EXPECT(e_confirmed.geometry_proven);
    EXPECT(e_stale_fallback.callbacks == 0);

    // ---- (F): provisional full-anchor ACK gate -----------------------------
    EXPECT(f_singleton.callbacks == 1);
    EXPECT(f_singleton.physical_complete);
    EXPECT(f_singleton.air_remaining_at_callback == 0);
    EXPECT(f_singleton.backstop_callbacks == 0);
    EXPECT(f_later_light.callbacks == 1);
    EXPECT(!f_later_light.physical_complete);
    EXPECT(f_later_light.air_remaining_at_callback > 0);
    EXPECT(f_later_light.one_sample_before_deadline == 1);
    EXPECT(f_later_light.at_deadline == 0);
    EXPECT(f_later_light.backstop_callbacks == 1);
    EXPECT(f_later_light.backstop_payload_seen);
    EXPECT(f_later_tail.callbacks == 1);
    EXPECT(f_later_tail.physical_complete);
    EXPECT(f_later_tail.air_remaining_at_callback == 0);
    EXPECT(f_later_tail.backstop_callbacks == 0);
    EXPECT(f_failed_anchor.callbacks == 0);
    EXPECT(f_failed_anchor.before_reset > 0);
    EXPECT(f_failed_anchor.backstop_callbacks == 1);
    EXPECT(f_failed_anchor.after_reset == 0);
    EXPECT(!a_trial.truncation_hold_active);
    EXPECT(a_trial.air_remaining_at_callback == 0);
    EXPECT(c_declined.air_remaining_at_callback == 0);
    EXPECT(d_climb.air_remaining_at_callback == 0);

    // ---- (G): exact physical-tail finalization -----------------------------
    EXPECT(g_physical_tail.callbacks == 1);
    EXPECT(g_physical_tail.group_size == 4);
    EXPECT(g_physical_tail.frame_mask == 0x0F);
    EXPECT(g_physical_tail.frames_recovered == 4);
    EXPECT(g_physical_tail.all_ok);
    EXPECT(g_physical_tail.geometry_proven);
    // Callback may trail the exact sample boundary by at most one feed chunk. It
    // must not consume even one guessed fallback frame of trailing silence.
    EXPECT(g_physical_tail.samples_at_callback >= g_physical_tail.physical_end_sample);
    EXPECT(g_physical_tail.samples_at_callback <=
           g_physical_tail.physical_end_sample + 4800);
    // Exactly one data-frame decode per physical member (the turbo frame decode,
    // ofdm_frame::decodeStatus, counted in decode_fixed_frame_total): no guessed fifth or
    // sixth member is decoded over the trailing silence.
    EXPECT(g_physical_tail.fixed_decode_calls == 4);
    // Same physical N=4 and stale configured N=6, but destroy the CRC tail while
    // retaining a substantive final OFDM member. With neither a decoded descriptor
    // nor a CRC-valid tail, guessed N=6 must not publish an ACK-driving callback.
    EXPECT(g_stale_fallback.callbacks == 0);
    EXPECT(g_stale_fallback.unknown_outcomes >= 1);

    if (g_failures == 0) {
        std::fprintf(stderr, "test_burst_stale_geometry: PASS\n");
        return 0;
    }
    std::fprintf(stderr, "test_burst_stale_geometry: %d FAILURE(S)\n", g_failures);
    return 1;
}
