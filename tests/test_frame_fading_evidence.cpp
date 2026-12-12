// test_frame_fading_evidence.cpp - every delivered frame carries its OWN fading measurement
// (SnrReading::frame_fading, INV-FADING-EVIDENCE-001), not a decoder's latched index.
//
// MC-DPSK: one receiver hears a burst over a flat channel, then a burst whose amplitude swings in
// time (a fade of the whole band). Each frame's temporal term must be its own: low on the flat burst,
// high on the faded one, while the decoder's latched index (SnrReading::fading_index) cannot move
// (an MC-DPSK DATA frame never refreshes it: BUG-FADING-CLASS-LATCHED-AT-CONNECT (b)).
//
// OFDM burst: a session's members reach the protocol through the group callback; each carries its
// own LTS's evidence there.
//
// OFDM: one receiver hears lone frames over a flat channel, then over a two-path channel. Until the
// session has a static carrier profile decorrelated from the frame (one ITU Good coherence time) a
// frame has no temporal term; after it, a flat frame's z against the no-fading null stays small and
// a two-path frame's (a selectivity the profile has not seen) is large.

#include "gui/modem/modem_engine.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/in_band.hpp"
#include "ultra/logging.hpp"
#include "ultra/snr_reading.hpp"
#include "ultra/tx_burst_normalization.hpp"

#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
using protocol::WaveformMode;

namespace {

constexpr const char* kLocal = "VE2ABC";
constexpr const char* kPeer = "W1AW";
constexpr float kRadioPeak = 0.8f;
constexpr float kNoiseRms = 0.3048f * 0.178f;  // in-band noise 15 dB under the modem reference
int failures = 0;

void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what.c_str());
    if (!ok) ++failures;
}

Bytes payloadBytes(size_t n, uint32_t seed) {
    Bytes b(n);
    uint32_t x = seed * 2654435761u + 12345u;
    for (auto& v : b) {
        x = x * 1664525u + 1013904223u;
        v = static_cast<uint8_t>(x >> 24);
    }
    return b;
}

// The burst at the radio's peak through `channel`, a noise lead-in and tail, white noise throughout.
template <typename Channel>
std::vector<float> onAir(std::vector<float> burst, std::mt19937& rng, Channel channel) {
    radio::normalizeTxBurstForHardware(burst, kRadioPeak);
    channel(burst);
    const double frac = in_band::noiseBandwidthHz() / 24000.0;
    std::normal_distribution<float> g(0.0f, static_cast<float>(kNoiseRms / std::sqrt(frac)));
    std::vector<float> air(24000, 0.0f);
    air.insert(air.end(), burst.begin(), burst.end());
    air.insert(air.end(), 72000, 0.0f);
    for (float& v : air) v += g(rng);
    return air;
}

void flat(std::vector<float>&) {}

// The whole band's amplitude swinging 1 +- 0.7 at 1.5 Hz (a fast flat fade).
void swinging(std::vector<float>& x) {
    for (size_t n = 0; n < x.size(); ++n) {
        const double t = static_cast<double>(n) / 48000.0;
        x[n] = static_cast<float>(x[n] * (1.0 + 0.7 * std::sin(2.0 * M_PI * 1.5 * t)));
    }
}

// Two paths 2 ms apart, the second at 0.8: notches every 500 Hz across the band.
void twoPath(std::vector<float>& x) {
    constexpr size_t kDelay = 96;
    std::vector<float> y(x);
    for (size_t n = kDelay; n < x.size(); ++n) y[n] += 0.8f * x[n - kDelay];
    x.swap(y);
}

std::vector<SnrReading> receive(ModemEngine& rx, const std::vector<float>& air) {
    std::vector<SnrReading> out;
    rx.setRawDataCallback([&](const Bytes&, bool, const SnrReading& r) { out.push_back(r); });
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    return out;
}

void mcDpskFramesCarryTheirOwnTemporal() {
    std::mt19937 rng(7);
    ModemEngine tx;
    tx.setLogPrefix("TX");
    tx.setLocalCallsign(kLocal);
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
    tx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::DBPSK, CodeRate::R1_4, 3, 8, 1024);
    ModemEngine rx;
    rx.setLogPrefix("RX");
    rx.setSynchronousMode(true);
    rx.setLocalCallsign(kPeer);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
    rx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::DBPSK, CodeRate::R1_4, 3, 8, 1024);

    auto burstOf = [&](uint16_t seq) {
        auto a = v2::DataFrame::makeData(kLocal, kPeer, static_cast<uint16_t>(2 * seq + 1), "evidence a");
        a.flags |= v2::Flags::MORE_FRAG;  // a frame follows in this burst
        return tx.transmitBurst(
            {a.serialize(), v2::DataFrame::makeData(kLocal, kPeer, static_cast<uint16_t>(2 * seq + 2), "evidence b").serialize()},
            seq);
    };
    const auto calm = receive(rx, onAir(burstOf(0), rng, flat));
    const auto faded = receive(rx, onAir(burstOf(1), rng, swinging));
    auto summary = [](const char* what, const std::vector<SnrReading>& rs) {
        for (const auto& r : rs) {
            std::printf("  %s: measured=%d index=%.3f freq=%.3f temporal=%.3f z=%.2f z_design=%.2f sd=%.2f "
                        "skew=%.2f latched=%.3f\n",
                        what, r.frame_fading.measured ? 1 : 0, r.frame_fading.index,
                        r.frame_fading.frequency, r.frame_fading.temporal, r.frame_fading.temporal_z,
                        r.frame_fading.temporal_z_design, r.frame_fading.temporal_z_design_sd,
                        r.frame_fading.temporal_z_design_skew, r.fading_index);
        }
    };
    summary("flat", calm);
    summary("swinging", faded);
    check(calm.size() == 2 && faded.size() == 2, "both MC-DPSK bursts decoded (2 + 2 frames)");
    if (calm.size() != 2 || faded.size() != 2) return;
    bool all_measured = true;
    for (const auto* rs : {&calm, &faded}) {
        for (const auto& r : *rs) all_measured = all_measured && r.frame_fading.measured &&
                                                 std::isfinite(r.frame_fading.temporal);
    }
    check(all_measured, "every MC-DPSK DATA frame carries its own temporal term");
    // Plumbing, not the estimator's quality (its flat-channel floor - the TX clip's per-symbol gain on
    // DBPSK - is the temporal statistic's own business): each frame's term must carry its own channel.
    // The swing alone has power (1 + a sin)^2, a = 0.7: power CV = sqrt(E p^2 - (E p)^2) / E p with
    // E p = 1 + a^2/2 and E p^2 = 1 + 3 a^2 + 3 a^4 / 8, so a temporal index (CV / 2) of ~0.40. Added
    // in quadrature to the flat floor it raises the term by at least half of that.
    constexpr double a = 0.7;
    const double ep = 1.0 + a * a / 2.0, ep2 = 1.0 + 3.0 * a * a + 3.0 * a * a * a * a / 8.0;
    const float swing_index = static_cast<float>(std::sqrt(ep2 - ep * ep) / ep / 2.0);
    const float calm_max = std::max(calm[0].frame_fading.temporal, calm[1].frame_fading.temporal);
    const float faded_min = std::min(faded[0].frame_fading.temporal, faded[1].frame_fading.temporal);
    check(faded_min > calm_max + 0.5f * swing_index,
          "the swinging channel's frames read their own fade (flat max " + std::to_string(calm_max) +
              ", swinging min " + std::to_string(faded_min) + ", swing alone " + std::to_string(swing_index) + ")");
    // The temporal term's significance and its design triple (INV-MCDPSK-TEMPORAL-Z-001) ride each
    // frame: z is ~N(0, 1) with no fading, so a flat frame stays inside 4 (6e-5 two-sided), and the
    // swing - correlated over the 2-symbol lag - clears classify's one-frame FADING bound of 3.
    bool z_carried = true;
    for (const auto* rs : {&calm, &faded}) {
        for (const auto& r : *rs) {
            z_carried = z_carried && std::isfinite(r.frame_fading.temporal_z) &&
                        std::isfinite(r.frame_fading.temporal_z_design) &&
                        r.frame_fading.temporal_z_design_sd > 0.0f;
        }
    }
    check(z_carried, "every MC-DPSK DATA frame carries its temporal z and the design channel's mean and spread");
    check(std::fabs(calm[0].frame_fading.temporal_z) < 4.0f && std::fabs(calm[1].frame_fading.temporal_z) < 4.0f,
          "the flat channel's z reads noise (|z| < 4)");
    check(faded[0].frame_fading.temporal_z > 3.0f && faded[1].frame_fading.temporal_z > 3.0f,
          "the swinging channel's z clears the one-frame FADING bound (> 3)");
    // The decoder's latched index is the same number on all four frames (or unmeasured on all):
    // the frames' own evidence is what moved.
    const auto same = [](float a, float b) { return (std::isnan(a) && std::isnan(b)) || a == b; };
    check(same(calm[0].fading_index, faded[1].fading_index),
          "the latched index did not follow the channel (the evidence did)");
}

void ofdmFramesCarryProfiledTemporal() {
    std::mt19937 rng(11);
    constexpr Modulation kMod = Modulation::QPSK;
    constexpr CodeRate kRate = CodeRate::R1_2;
    ModemEngine tx;
    tx.setLogPrefix("TX");
    tx.setLocalCallsign(kLocal);
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, kMod, kRate);
    tx.setCarrierLdpcInterleaver(true);
    tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
    const int cw = tx.getFixedFrameCodewords();
    const size_t cap = v2::getFixedFramePayloadCapacity(kRate, cw);
    ModemEngine rx;
    rx.setLogPrefix("RX");
    rx.setSynchronousMode(true);
    rx.setLocalCallsign(kPeer);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, kMod, kRate);
    rx.setCarrierLdpcInterleaver(true);
    rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
    rx.crossConnectedWaveform(WaveformMode::OFDM_CHIRP, kMod, kRate, cw, 0, 0);

    constexpr int kFlat = 8, kSelective = 3;
    std::vector<SnrReading> flat_frames, selective_frames;
    for (int k = 0; k < kFlat + kSelective; ++k) {
        const auto burst = tx.transmit(
            v2::makeFixedDataFrame(kLocal, kPeer, static_cast<uint16_t>(1 + k), payloadBytes(cap, 5u + k), kRate, cw)
                .serialize());
        const auto rs = k < kFlat ? receive(rx, onAir(burst, rng, flat)) : receive(rx, onAir(burst, rng, twoPath));
        for (const auto& r : rs) {
            std::printf("  %s %d: measured=%d index=%.3f freq=%.3f temporal=%.3f z=%.2f coh=%d\n",
                        k < kFlat ? "flat" : "two-path", k, r.frame_fading.measured ? 1 : 0, r.frame_fading.index,
                        r.frame_fading.frequency, r.frame_fading.temporal, r.frame_fading.temporal_z,
                        r.frame_fading.coherence_valid ? 1 : 0);
            (k < kFlat ? flat_frames : selective_frames).push_back(r);
        }
    }
    check(static_cast<int>(flat_frames.size()) == kFlat && static_cast<int>(selective_frames.size()) == kSelective,
          "every OFDM frame decoded (" + std::to_string(flat_frames.size()) + " + " +
              std::to_string(selective_frames.size()) + ")");
    bool measured = !flat_frames.empty();
    for (const auto& r : flat_frames) measured = measured && r.frame_fading.measured;
    for (const auto& r : selective_frames) measured = measured && r.frame_fading.measured;
    check(measured, "every decoded OFDM frame carries its LTS's evidence");
    check(!flat_frames.empty() && std::isnan(flat_frames.front().frame_fading.temporal) &&
              std::isfinite(flat_frames.front().frame_fading.frequency),
          "the first frame has no static profile yet: a frequency term, no temporal term");
    int profiled = 0;
    float flat_z_max = 0.0f;
    for (const auto& r : flat_frames) {
        if (!std::isfinite(r.frame_fading.temporal_z)) continue;
        ++profiled;
        flat_z_max = std::max(flat_z_max, std::fabs(r.frame_fading.temporal_z));
    }
    check(profiled >= 3, "the later flat frames are read against the profile (" + std::to_string(profiled) + ")");
    check(profiled > 0 && flat_z_max < 4.0f,
          "a flat frame's temporal z stays inside the no-fading null (max |z| " + std::to_string(flat_z_max) + ")");
    float sel_z_min = INFINITY;
    for (const auto& r : selective_frames) {
        sel_z_min = std::min(sel_z_min, std::isfinite(r.frame_fading.temporal_z) ? r.frame_fading.temporal_z : -INFINITY);
    }
    check(!selective_frames.empty() && sel_z_min > 6.0f,
          "a two-path frame the profile has not seen reads far outside the null (min z " + std::to_string(sel_z_min) + ")");
}

// An OFDM session's data arrives in bursts, whose members reach the protocol through the group
// callback, never deliverFrame: each member's evidence must ride the group path
// (getLastGroupFadingEvidenceFrames), each from its own LTS.
void ofdmBurstMembersCarryTheirOwnEvidence() {
    std::mt19937 rng(13);
    constexpr Modulation kMod = Modulation::QPSK;
    constexpr CodeRate kRate = CodeRate::R1_2;
    ModemEngine tx;
    tx.setLogPrefix("TX");
    tx.setLocalCallsign(kLocal);
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, kMod, kRate);
    tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
    const int cw = protocol::connection_policy::recommendCWCount(kMod, kRate, WaveformMode::OFDM_CHIRP);
    tx.crossConnectedWaveform(WaveformMode::OFDM_CHIRP, kMod, kRate, cw, 0, 0);
    const int ofdm_cw = tx.getFixedFrameCodewords();
    constexpr int kMembers = 4;
    std::vector<Bytes> group;
    for (int i = 0; i < kMembers; ++i) {
        group.push_back(v2::makeFixedDataFrame(kLocal, kPeer, static_cast<uint16_t>(30 + i),
                                               payloadBytes(40, 21u + static_cast<uint32_t>(i)), kRate, ofdm_cw)
                            .serialize());
    }
    const auto burst = tx.transmitBurst(group);
    ModemEngine rx;
    rx.setLogPrefix("RX");
    rx.setSynchronousMode(true);
    rx.setLocalCallsign(kPeer);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, kMod, kRate);
    rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
    rx.crossConnectedWaveform(WaveformMode::OFDM_CHIRP, kMod, kRate, cw, 0, 0);
    std::vector<FadingEvidence> members;
    uint16_t mask = 0;
    int groups = 0;
    rx.setBurstGroupCallback([&](uint16_t, const std::vector<Bytes>&, bool, float, uint16_t frame_mask,
                                 uint8_t, bool) {
        ++groups;
        mask = frame_mask;
        members = rx.getLastGroupFadingEvidenceFrames();
    });
    receive(rx, onAir(burst, rng, flat));
    for (size_t i = 0; i < members.size(); ++i) {
        const FadingEvidence& e = members[i];
        std::printf("  member %zu: decoded=%d measured=%d index=%.3f freq=%.3f\n", i, (mask >> i) & 1u,
                    e.measured ? 1 : 0, e.index, e.frequency);
    }
    check(groups == 1 && static_cast<int>(members.size()) == kMembers,
          "the burst reached the group callback with one evidence slot per member (" +
              std::to_string(members.size()) + ")");
    int measured = 0, distinct = 0;
    for (size_t i = 0; i < members.size(); ++i) {
        if (members[i].measured && ((mask >> i) & 1u)) ++measured;
        if (i > 0 && members[i].frequency != members[i - 1].frequency) ++distinct;
    }
    check(measured == kMembers, "every decoded member carries its LTS's evidence (" + std::to_string(measured) + ")");
    check(distinct == kMembers - 1, "each member's evidence is its own LTS's, not a copy of another's");
}

}  // namespace

int main() {
    setLogLevel(LogLevel::WARN);
    mcDpskFramesCarryTheirOwnTemporal();
    ofdmFramesCarryProfiledTemporal();
    ofdmBurstMembersCarryTheirOwnEvidence();
    std::printf("%s (%d failures)\n", failures == 0 ? "PASS" : "FAIL", failures);
    return failures == 0 ? 0 : 1;
}
