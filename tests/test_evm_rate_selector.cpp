// Tests for the effective-SNR rate selector (protocol/evm_rate_selector.hpp).
//
// Properties under test — the ones the outcome-only latent controller lacks:
//   1. Margin is visible from ANY rung: frames received on QPSK R1/2 predict 16QAM R2/3.
//   2. A fade is rung-independent: faded frames lower every rung's predicted success, so a
//      deep fade does not make a lower rung look like an escape.
//   3. The outer-loop margin moves on calibration error only: a loss the frames' own EVMs
//      predicted leaves it unchanged; a loss they did not predict raises it.
//   4. Window and readiness: unmeasured frames are skipped, the window holds kWindowFrames.
//   5. Thresholds are carried between constellations (ofdm/dd_evm_model.hpp): a rung's own
//      threshold applies to its own constellation's frames, and frames of another
//      constellation are compared with the reading THEY give at the same true SNR.

#include "protocol/connection_policy.hpp"
#include "protocol/evm_rate_selector.hpp"
#include "protocol/file_transfer.hpp"
#include "protocol/frame_v2.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::protocol;

namespace {

int tests_run = 0;
int tests_failed = 0;

#define CHECK(cond, msg) \
    do { \
        ++tests_run; \
        if (!(cond)) { ++tests_failed; std::cout << "FAIL: " << msg << "\n"; } \
    } while (0)

LatentRateController::RungGeometryTable productionGeometry() {
    LatentRateController::RungGeometryTable table{};
    for (uint8_t r = kRungIdxQpskR14; r < kRungIdxCount; ++r) {
        const auto candidate = coherentRungFromIndex(r);
        if (!coherentRungLocallyEnabled(candidate.mod, candidate.rate)) continue;
        const int cw = connection_policy::recommendCWCount(
            candidate.mod, candidate.rate, WaveformMode::OFDM_CHIRP);
        const size_t capacity = v2::getFixedFramePayloadCapacity(candidate.rate, cw);
        if (capacity <= FileTransferController::FILE_DATA_OVERHEAD) continue;
        const uint32_t burst_ms = connection_policy::wideOFDMBurstAirtimeMs(
            candidate.mod, candidate.rate, 5, cw);
        table[r] = {static_cast<float>(capacity - FileTransferController::FILE_DATA_OVERHEAD),
                    5, static_cast<float>(burst_ms + 1790) / 1000.0f};
    }
    return table;
}

std::vector<float> frames(float evm_db, int n) { return std::vector<float>(n, evm_db); }

void test_margin_is_visible_from_any_rung() {
    // Clean frames received on QPSK R1/2: an outcome-only estimator learns nothing above
    // R1/2's saturation, but their EVM says 16QAM R2/3 would decode them.
    EvmRateSelector sel;
    sel.observeGroup(kRungIdxQpskR12, frames(20.0f, 5), 5, 5);
    CHECK(sel.ready(), "one five-frame group is enough to decide");
    CHECK(sel.successProb(kRungIdxQam16R23) > 0.99f &&
              sel.successProb(kRungIdxQam32R23) > 0.99f,
          "20 dB EVM frames predict 16QAM R2/3 and 32QAM R2/3 decode them");
    const auto pick = sel.best(productionGeometry());
    CHECK(pick.rung == kRungIdxQam64R34,
          "AWGN-like 20 dB frames select the densest rung, 64QAM R3/4, directly from R1/2 (got "
              << static_cast<int>(pick.rung) << ")");

    // QPSK frames midway between QPSK R2/3's threshold and 8PSK R2/3's threshold as QPSK
    // frames read it: the first decodes them, the second does not.
    const float t_qpsk = evmThresholdOnFramesDb(kRungIdxQpskR23, Modulation::QPSK);
    const float t_8psk = evmThresholdOnFramesDb(kRungIdxQam8R23, Modulation::QPSK);
    CHECK(t_8psk - t_qpsk > 1.5f,
          "8PSK R2/3 sits >1.5 dB above QPSK R2/3 on QPSK frames (" << t_qpsk << ", " << t_8psk
                                                                     << ")");
    EvmRateSelector mid;
    mid.observeGroup(kRungIdxQpskR23, frames(0.5f * (t_qpsk + t_8psk), 5), 5, 5);
    CHECK(mid.successProb(kRungIdxQpskR23) > 0.9f, "the midway frames decode on QPSK R2/3");
    CHECK(mid.successProb(kRungIdxQam8R23) < 0.1f, "and fail on 8PSK R2/3");
    const auto p8 = mid.best(productionGeometry());
    CHECK(p8.rung >= kRungIdxQpskR23 && p8.rung <= kRungIdxQpskR34,
          "midway frames select a QPSK R2/3-R3/4 rung (got " << static_cast<int>(p8.rung) << ")");
}

void test_fade_is_rung_independent() {
    // Window: 15 frames at 12 dB and 5 frames in a deep fade (2 dB). The fade costs every
    // rung the same 5/20 — QPSK R2/3 is no escape from it.
    EvmRateSelector sel;
    for (int g = 0; g < 3; ++g) sel.observeGroup(kRungIdxQam8R23, frames(12.0f, 5), 5, 5);
    sel.observeGroup(kRungIdxQam8R23, frames(2.0f, 5), 0, 5);
    const float p23 = sel.successProb(kRungIdxQpskR23);
    const float p8 = sel.successProb(kRungIdxQam8R23);
    CHECK(std::fabs(p23 - 0.75f) < 0.02f && std::fabs(p8 - 0.75f) < 0.03f,
          "a deep fade costs QPSK R2/3 and 8PSK R2/3 the same fraction (" << p23 << ", " << p8
                                                                         << ")");
    CHECK(sel.best(productionGeometry()).rung >= kRungIdxQam8R23,
          "so the selector does not escape to a lower rung through it");
}

void test_margin_moves_on_calibration_error_only() {
    EvmRateSelector fade;
    fade.observeGroup(kRungIdxQam8R23, frames(4.0f, 5), 0, 5);   // predicted 0, delivered 0
    CHECK(std::fabs(fade.marginDb()) < 0.05f,
          "a loss its own frames' EVM predicted leaves the margin unchanged ("
              << fade.marginDb() << ")");

    EvmRateSelector miscal;
    miscal.observeGroup(kRungIdxQam8R23, frames(13.0f, 5), 0, 5);  // predicted 5, delivered 0
    CHECK(miscal.marginDb() > 1.9f,
          "an unpredicted crater raises the margin by the full step (" << miscal.marginDb()
                                                                      << ")");
    // A raised margin lowers every rung's success at the same EVM.
    EvmRateSelector clean;
    clean.observeGroup(kRungIdxQam8R23, frames(13.0f, 5), 5, 5);
    CHECK(miscal.successProb(kRungIdxQam16R23) < clean.successProb(kRungIdxQam16R23),
          "the margin is common-mode: it makes the denser rungs harder to choose");

    // Bounded: no amount of evidence pushes it past its clamp.
    for (int i = 0; i < 50; ++i) miscal.observeGroup(kRungIdxQam8R23, frames(20.0f, 5), 0, 5);
    CHECK(miscal.marginDb() <= EvmRateSelector::kMarginMaxDb + 1e-6f, "margin is clamped");
}

// BUG-LATENT-RATE-CLIMB-NO-BACKOFF (TNC/GUI AWGN 3 dB, peak-limited TX): R1/4 and R1/2 frames read
// the same EVM; R1/4 decodes every one, R1/2 none. A common margin swung -1.1 / +0.6 dB with the
// incumbent and re-certified R1/2 after every R1/4 group. Each rung's margin learns from its own
// groups only, so after one failed R1/2 group R1/4's successes no longer make R1/2 look viable.
void test_rung_margins_do_not_cancel() {
    EvmRateSelector sel;
    for (int g = 0; g < 3; ++g) sel.observeGroup(kRungIdxQpskR14, frames(4.85f, 8), 8, 8);
    sel.observeGroup(kRungIdxQpskR12, frames(4.85f, 4), 0, 4);
    const float after_fail = sel.successProb(kRungIdxQpskR12);
    for (int g = 0; g < 6; ++g) sel.observeGroup(kRungIdxQpskR14, frames(4.85f, 8), 8, 8);
    const float later = sel.successProb(kRungIdxQpskR12);
    CHECK(later <= after_fail + 0.01f,  // window mix only, not a margin leak
          "R1/4's clean groups do not raise R1/2's predicted success (" << after_fail << " -> "
                                                                       << later << ")");
    CHECK(later < 0.3f, "R1/2 stays predicted unviable on these frames (" << later << ")");
    CHECK(sel.successProb(kRungIdxQpskR14) > 0.85f,
          "R1/4 stays predicted to decode its frames (" << sel.successProb(kRungIdxQpskR14) << ")");
    // The calibration is not a ban: frames 2 dB stronger clear R1/2's learned margin.
    EvmRateSelector up = sel;
    for (int g = 0; g < 3; ++g) up.observeGroup(kRungIdxQpskR14, frames(7.5f, 8), 8, 8);
    CHECK(up.successProb(kRungIdxQpskR12) > 0.6f,
          "a stronger channel makes R1/2 viable again (" << up.successProb(kRungIdxQpskR12) << ")");
}

void test_window_and_unmeasured_frames() {
    EvmRateSelector sel;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    sel.observeGroup(kRungIdxQpskR23, {nan, nan, 10.0f}, 3, 3);
    CHECK(sel.frames() == 1 && !sel.ready(), "unmeasured frames are skipped, not counted");
    CHECK(std::fabs(sel.marginDb()) < 1e-6f,
          "a partly unmeasured group does not calibrate the margin");
    for (int g = 0; g < 10; ++g) sel.observeGroup(kRungIdxQpskR23, frames(15.0f, 5), 5, 5);
    CHECK(sel.frames() == EvmRateSelector::kWindowFrames, "the window holds kWindowFrames");
    sel.reset();
    CHECK(sel.frames() == 0 && !sel.ready() && sel.marginDb() == 0.0f, "reset clears all");
}

void test_climb_mode_only_takes_reliable_rungs() {
    const auto geometry = productionGeometry();
    EvmRateSelector awgn;
    awgn.observeGroup(kRungIdxQpskR12, frames(18.0f, 5), 5, 5);
    // 18 dB on QPSK frames clears 64QAM R3/4's threshold as QPSK frames read it (15.6 dB).
    CHECK(awgn.bestReliable(geometry, kRungIdxNone, LatentRateController::kCapProb) ==
              kRungIdxQam64R34,
          "AWGN-like frames: 64QAM R3/4 is reliable, so a climb may go straight to it");
    // 8PSK frames: four well above 16QAM R2/3's threshold as 8PSK frames read it, one between
    // 8PSK R2/3's own threshold and that: 16QAM R2/3 decodes ~80 %, 8PSK R2/3 all but certainly.
    const float t16 = evmThresholdOnFramesDb(kRungIdxQam16R23, Modulation::QAM8);
    const float t8 = evmDecodeThresholdDb(kRungIdxQam8R23);
    CHECK(t16 - t8 > 1.2f, "16QAM R2/3 sits above 8PSK R2/3 on 8PSK frames");
    EvmRateSelector fading;
    for (int g = 0; g < 4; ++g) {
        const float hi = t16 + 1.5f, lo = t8 + 0.7f;
        fading.observeGroup(kRungIdxQam8R23, {hi, hi, hi, hi, lo}, 5, 5);
    }
    CHECK(fading.bestReliable(geometry, kRungIdxNone, LatentRateController::kCapProb) ==
              kRungIdxQam8R23,
          "16QAM R2/3 at ~80 % is not a reliable climb; 8PSK R2/3 is");
    EvmRateSelector weak;
    weak.observeGroup(kRungIdxQpskR12, frames(3.0f, 5), 0, 5);
    CHECK(weak.bestReliable(geometry, kRungIdxNone, LatentRateController::kCapProb) ==
              kRungIdxNone,
          "no rung qualifies on faded frames: the latent decision stands");
}

void test_hold_must_pay_demotes_to_a_lower_rung_that_delivers_more() {
    const auto geometry = productionGeometry();
    // Frames between QPSK R1/4's and R1/2's thresholds: R1/2 mostly fails, R1/4 decodes.
    const float t14 = evmDecodeThresholdDb(kRungIdxQpskR14);
    const float t12 = evmDecodeThresholdDb(kRungIdxQpskR12);
    CHECK(t12 > t14 + 0.5f, "QPSK R1/2 sits above R1/4");
    EvmRateSelector drop;
    const float between = 0.5f * (t14 + t12);
    for (int g = 0; g < 4; ++g) drop.observeGroup(kRungIdxQpskR12, frames(between, 5), 1, 5);
    CHECK(drop.successProb(kRungIdxQpskR12) < 0.5f && drop.successProb(kRungIdxQpskR14) > 0.7f,
          "fixture: R1/2 bad, R1/4 good (P " << drop.successProb(kRungIdxQpskR12) << " / "
                                              << drop.successProb(kRungIdxQpskR14) << ")");
    CHECK(drop.demoteIfLowerPays(geometry, kRungIdxQpskR12) == kRungIdxQpskR14,
          "a held R1/2 the window prices below R1/4 is demoted to R1/4");
    // Frames well above R1/2's threshold: holding R1/2 pays, nothing moves.
    EvmRateSelector clean;
    for (int g = 0; g < 4; ++g) clean.observeGroup(kRungIdxQpskR12, frames(t12 + 4.0f, 5), 5, 5);
    CHECK(clean.demoteIfLowerPays(geometry, kRungIdxQpskR12) == kRungIdxNone,
          "a reliable incumbent is never demoted");
    CHECK(drop.demoteIfLowerPays(geometry, kRungIdxQpskR14) == kRungIdxNone,
          "nothing below the bottom rung");
}

void test_thresholds_are_ordered() {
    // Within a modulation, a higher code rate needs more EVM; across the ladder the densest
    // enabled rung needs the most.
    CHECK(evmDecodeThresholdDb(kRungIdxQpskR14) < evmDecodeThresholdDb(kRungIdxQpskR12) &&
              evmDecodeThresholdDb(kRungIdxQpskR12) < evmDecodeThresholdDb(kRungIdxQpskR23) &&
              evmDecodeThresholdDb(kRungIdxQpskR23) < evmDecodeThresholdDb(kRungIdxQpskR34),
          "QPSK thresholds rise with code rate");
    CHECK(evmDecodeThresholdDb(kRungIdxQam8R23) < evmDecodeThresholdDb(kRungIdxQam8R34),
          "8PSK thresholds rise with code rate");
    CHECK(evmDecodeThresholdDb(kRungIdxQam16R12) < evmDecodeThresholdDb(kRungIdxQam16R23) &&
              evmDecodeThresholdDb(kRungIdxQam16R23) < evmDecodeThresholdDb(kRungIdxQam16R34),
          "16QAM thresholds rise with code rate");
    CHECK(evmDecodeThresholdDb(kRungIdxQpskR34) < evmDecodeThresholdDb(kRungIdxQam8R23) &&
              evmDecodeThresholdDb(kRungIdxQam8R23) < evmDecodeThresholdDb(kRungIdxQam16R23),
          "denser modulation at the same rate needs more EVM");
    CHECK(evmDecodeThresholdDb(kRungIdxQam16R34) < evmDecodeThresholdDb(kRungIdxQam32R23),
          "32QAM R2/3 needs more than 16QAM R3/4");
}

void test_thresholds_carried_between_constellations() {
    // Own constellation: identity, for every rung.
    for (uint8_t r = kRungIdxQpskR14; r < kRungIdxCount; ++r) {
        const auto pick = coherentRungFromIndex(r);
        CHECK(evmThresholdOnFramesDb(r, pick.mod) == evmDecodeThresholdDb(r),
              "rung " << static_cast<int>(r) << " keeps its own threshold on its own frames");
    }
    // 32QAM frames read high near 32QAM's threshold, so on 16QAM frames the same channel reads
    // lower: the threshold a 16QAM link must clear to climb is below 32QAM's own.
    const float own32 = evmDecodeThresholdDb(kRungIdxQam32R23);
    const float on16 = evmThresholdOnFramesDb(kRungIdxQam32R23, Modulation::QAM16);
    CHECK(on16 < own32 - 1.0f && on16 > own32 - 3.0f,
          "32QAM R2/3 on 16QAM frames: " << on16 << " vs own " << own32);
    // Measured (measure_ack_fer AWGN): 16QAM frames read 15.2 dB at 18 dB, where
    // 32QAM R2/3 loses no frame, and 13.0 dB at 15 dB, where it loses every frame.
    EvmRateSelector at18;
    at18.observeGroup(kRungIdxQam16R23, frames(15.2f, 5), 5, 5);
    CHECK(at18.successProb(kRungIdxQam32R23) > LatentRateController::kCapProb,
          "16QAM frames at 18 dB AWGN predict 32QAM R2/3 reliably ("
              << at18.successProb(kRungIdxQam32R23) << ")");
    EvmRateSelector at15;
    at15.observeGroup(kRungIdxQam16R23, frames(13.0f, 5), 5, 5);
    CHECK(at15.successProb(kRungIdxQam32R23) < 0.5f,
          "16QAM frames at 15 dB AWGN do not (" << at15.successProb(kRungIdxQam32R23) << ")");
    CHECK(at15.bestReliable(productionGeometry(), kRungIdxNone,
                            LatentRateController::kCapProb) != kRungIdxQam32R23,
          "so no climb to 32QAM there");
    // A mixed window: each frame against its own constellation's reading.
    EvmRateSelector mixed;
    mixed.observeGroup(kRungIdxQam16R23, frames(15.2f, 5), 5, 5);
    mixed.observeGroup(kRungIdxQam32R23, frames(own32 + 2.0f, 5), 5, 5);
    CHECK(mixed.successProb(kRungIdxQam32R23) > 0.95f,
          "16QAM and 32QAM frames on one good channel agree");
}

}  // namespace

// One group is one fade realization: its frames are adjacent in time (one coherence interval on
// Good), so it cannot certify a jump of several rungs. After a crossing reset the window, one group
// at a crest took 8PSK R2/3 to 32QAM R2/3 and the next 32QAM group failed whole (GUI, two seeds).
void test_multi_rung_climb_needs_two_groups() {
    EvmRateSelector s;
    CHECK(s.groupsInWindow() == 0 && !s.multiRungClimbReady(), "empty window");
    s.observeGroup(kRungIdxQam8R23, frames(25.0f, 5), 5, 5);
    CHECK(s.ready() && s.groupsInWindow() == 1 && !s.multiRungClimbReady(),
          "one group: ready for the next rung only");
    s.observeGroup(kRungIdxQam8R23, frames(25.0f, 5), 5, 5);
    CHECK(s.groupsInWindow() == 2 && s.multiRungClimbReady(),
          "two groups: two realizations agree, a multi-rung climb may follow");
    for (int g = 0; g < 6; ++g) s.observeGroup(kRungIdxQam8R23, frames(25.0f, 5), 5, 5);
    CHECK(s.groupsInWindow() == EvmRateSelector::kWindowFrames / 5,
          "the window keeps only its last 20 frames' groups");
    EvmRateSelector big;
    big.observeGroup(kRungIdxQam8R23, frames(25.0f, 25), 25, 25);
    CHECK(big.groupsInWindow() == 1 && !big.multiRungClimbReady(),
          "a long single group is still one realization");
    s.reset();
    CHECK(s.groupsInWindow() == 0, "a reset (a waveform crossing) empties it");
}


// A 500 Hz link fades flat: one group is one fade realization, so a window demotion against the
// posterior waits for two groups there. Wideband (many coherence bandwidths per group) is unchanged.
void test_flat_fading_demotion_needs_two_groups() {
    EvmRateSelector wide;
    wide.observeGroup(kRungIdxQam8R23, frames(9.0f, 4), 3, 4);
    CHECK(!wide.flatFadingLink() && wide.demotionReady(),
          "wideband: one group may demote (unchanged)");
    EvmRateSelector narrow;
    narrow.setFlatFadingLink(true);
    CHECK(!narrow.demotionReady(), "flat link, empty window: no demotion");
    narrow.observeGroup(kRungIdxQam8R23, frames(9.0f, 4), 3, 4);
    CHECK(!narrow.demotionReady(), "flat link, one group: no demotion against the posterior");
    narrow.observeGroup(kRungIdxQam8R23, frames(9.0f, 4), 3, 4);
    CHECK(narrow.demotionReady(), "flat link, two groups: the window may demote");
    narrow.reset();
    CHECK(!narrow.flatFadingLink(), "reset returns to the wideband rule (set per QSO)");
}

// The 500 Hz dense-rung gate: a constellation's frames holding within the bound over three groups.
void test_steady_channel() {
    EvmRateSelector awgn;
    for (int g = 0; g < 3; ++g) awgn.observeGroup(kRungIdxQam8R23, {13.4f, 13.5f}, 2, 2);
    CHECK(awgn.steadyChannel(0.52f, 3), "AWGN-like frames (0.1 dB) are steady");
    // A climb: the new constellation reads its own (higher) EVM; its first group keeps the verdict.
    awgn.observeGroup(kRungIdxQam16R34, {16.1f, 16.0f}, 2, 2);
    CHECK(awgn.steadyChannel(0.52f, 3), "a climb's first clean group keeps a steady verdict");
    EvmRateSelector lone;
    lone.observeGroup(kRungIdxQam8R23, {13.4f}, 1, 1);
    lone.observeGroup(kRungIdxQam16R34, {16.0f}, 1, 1);
    lone.observeGroup(kRungIdxQpskR34, {12.0f}, 1, 1);
    CHECK(!lone.steadyChannel(0.52f, 3), "one frame per constellation proves nothing");
    EvmRateSelector two;
    for (int g = 0; g < 2; ++g) two.observeGroup(kRungIdxQam8R23, {13.4f, 13.5f}, 2, 2);
    CHECK(!two.steadyChannel(0.52f, 3), "two groups are too few");
    EvmRateSelector fade;
    fade.observeGroup(kRungIdxQam8R23, {13.0f, 12.5f}, 2, 2);
    fade.observeGroup(kRungIdxQam8R23, {9.5f, 10.2f}, 2, 2);
    fade.observeGroup(kRungIdxQam8R23, {12.0f, 11.1f}, 2, 2);
    CHECK(!fade.steadyChannel(0.52f, 3), "fading frames (1-2 dB) are not steady");
}

// MULTI-CARRIER EFFECTIVE SNR (ofdm/effective_snr.hpp) + the code family's mutual-information decode
// model (miDecodeProbability, INV-RATE-EVM-003): given each frame's effective SNR, the selector judges
// a rung on the mutual information its code would see of the frame's carriers.
void test_effective_readings_judge_each_rung() {
    namespace es = ultra::effective_snr;
    // 1. Flat channel: each rung's 50 % point sits at its measured AWGN decode threshold (true SNR,
    //    measure_ack_fer burst groups 2026-12-04, AWGN only; the gaps were fitted on AWGN + Good).
    struct Point { uint8_t rung; double measured_db; };
    const Point points[] = {{kRungIdxQpskR12, 0.6}, {kRungIdxQpskR23, 2.6}, {kRungIdxQpskR34, 3.6},
                            {kRungIdxQam8R23, 6.7}, {kRungIdxQam16R23, 8.3}};
    double worst = 0.0;
    for (const auto& pt : points) {
        const CoherentPick cp = coherentRungFromIndex(pt.rung);
        const double eta = es::snrForMiDb(cp.mod, exactCodeRate(cp.rate) + miCodeGapBits(pt.rung));
        worst = std::max(worst, std::fabs(eta - pt.measured_db));
        const float p = miDecodeProbability(pt.rung, eta);
        CHECK(std::fabs(p - 0.5f) < 0.01f, "the MI model is 50 % at its own threshold");
    }
    std::cout << "  flat channel: worst |MI-model threshold - measured AWGN threshold| " << worst << " dB\n";
    CHECK(worst < 0.6, "the MI model's flat-channel thresholds match the measured ones (+-0.6 dB)");

    // 2. Erased carriers (a quarter of them: an SSB filter's stop band and transition): the pooled
    //    reading skips erased cells and reads only the healthy carriers; the effective SNR counts the
    //    erased carriers' bits as lost. At a true 20 dB, 64QAM R3/4 cannot carry 3/4 of 44/59 of its
    //    bits; 16QAM R2/3 and QPSK R1/2 still can.
    const float good = static_cast<float>(es::readingAtTrueSnrDb(Modulation::QPSK, 20.0));
    std::vector<es::CarrierReading> carriers(44, {good, 1.0});
    for (int i = 0; i < 15; ++i) carriers.push_back({good, 0.0});
    const FrameCarrierReadings frame{Modulation::QPSK, carriers};
    EvmRateSelector pooled_only, effective;
    pooled_only.observeGroup(kRungIdxQpskR12, frames(good, 5), 5, 5);
    effective.observeGroup(kRungIdxQpskR12, frames(good, 5), 5, 5,
                           std::vector<FrameCarrierReadings>(5, frame));
    std::cout << "  15 of 59 carriers erased at 20 dB: P(64QAM R3/4) pooled "
              << pooled_only.successProb(kRungIdxQam64R34) << " effective "
              << effective.successProb(kRungIdxQam64R34) << "; P(16QAM R2/3) "
              << pooled_only.successProb(kRungIdxQam16R23) << " / "
              << effective.successProb(kRungIdxQam16R23) << "\n";
    CHECK(pooled_only.successProb(kRungIdxQam64R34) > 0.9f &&
              effective.successProb(kRungIdxQam64R34) < 0.1f,
          "erased carriers: 64QAM R3/4 fails on the bits it lost (the pooled reading never saw them)");
    CHECK(effective.successProb(kRungIdxQam16R23) > 0.9f &&
              effective.successProb(kRungIdxQpskR12) > 0.99f,
          "erased carriers: 16QAM R2/3 and QPSK R1/2 still carry their rate");
}

// Peak control ON (CTest EvmRateSelectorClipped, the production default): a frame of QPSK R1/2
// (clipped hard, a low clip floor and the largest power gain) judged for 64QAM R3/4 (clipped
// lightly). The clip carry is applied per carrier BEFORE the mutual information is pooled
// (BUG-MI-PEAK-CARRY-AFTER-POOLING): until 2026-12-04 the selector pooled first and then shifted the
// pooled SNR by the clip carry, which credited erased carriers with what only the live ones gain
// (P(64QAM R3/4) 0.9999 on a frame whose quarter of carriers carried nothing).
void test_clip_carry_is_per_carrier() {
    std::cout << "test_clip_carry_is_per_carrier\n";
    namespace es = effective_snr;
    CHECK(peak_control::enabled(), "run with production peak control");
    const auto a = peak_control::chooseHeadroom(evmDecodeThresholdDb(kRungIdxQpskR12));
    const auto b = peak_control::chooseHeadroom(evmDecodeThresholdDb(kRungIdxQam64R34));
    CHECK(a.sdr_db < b.sdr_db && a.curve_g_db > b.curve_g_db,
          "QPSK R1/2 clips harder than 64QAM R3/4 (lower floor, more power)");
    // Every live carrier at a thermal 25 dB at QPSK R1/2's power: on its clipped frame it reads the
    // thermal noise plus the clip's distortion.
    const double thermal_db = 25.0;
    const double gamma_frame_db =
        -10.0 * std::log10(std::pow(10.0, -thermal_db / 10.0) + peak_control::invSdrLinear(a));
    const double reading = es::readingAtTrueSnrDb(Modulation::QPSK, gamma_frame_db);
    FrameCarrierReadings full{Modulation::QPSK, std::vector<CarrierReading>(59, {reading, 1.0})};
    FrameCarrierReadings cut = full;
    for (int k = 0; k < 15; ++k) cut.carriers[static_cast<size_t>(k)].weight = 0.0;

    // A flat frame: the carry is the clip model on the one SNR (the effective SNR's identity).
    const auto carry = EvmRateSelector::clipCarry(kRungIdxQpskR12, kRungIdxQam64R34);
    const double gamma_target_db = es::carryTrueSnrDb(gamma_frame_db, carry);
    const double model_db =
        -10.0 * std::log10(std::pow(10.0, -(thermal_db - (a.curve_g_db - b.curve_g_db)) / 10.0) +
                           peak_control::invSdrLinear(b));
    const auto rr_full = EvmRateSelector::rungReadings(kRungIdxQpskR12, full);
    std::cout << "  QPSK R1/2 frame " << gamma_frame_db << " dB true -> 64QAM R3/4 frame "
              << gamma_target_db << " dB (model " << model_db << "), effective "
              << rr_full[kRungIdxQam64R34] << " dB\n";
    CHECK(std::fabs(gamma_target_db - model_db) < 0.01,
          "the carry moves the thermal SNR by the power difference and swaps the clip floors");
    CHECK(std::fabs(rr_full[kRungIdxQam64R34] - gamma_target_db) < 0.1,
          "flat frame: the effective SNR is the carried SNR");
    CHECK(std::fabs(rr_full[kRungIdxQpskR12] - gamma_frame_db) < 0.1,
          "flat frame on its own rung: no carry");

    EvmRateSelector s_full, s_cut;
    s_full.observeGroup(kRungIdxQpskR12, frames(static_cast<float>(reading), 5), 5, 5,
                        std::vector<FrameCarrierReadings>(5, full));
    s_cut.observeGroup(kRungIdxQpskR12, frames(static_cast<float>(reading), 5), 5, 5,
                       std::vector<FrameCarrierReadings>(5, cut));
    const auto rr_cut = EvmRateSelector::rungReadings(kRungIdxQpskR12, cut);
    std::cout << "  P(64QAM R3/4): every carrier live " << s_full.successProb(kRungIdxQam64R34)
              << ", 15 of 59 erased " << s_cut.successProb(kRungIdxQam64R34) << " (effective "
              << rr_cut[kRungIdxQam64R34] << " dB); P(QPSK R1/2) erased "
              << s_cut.successProb(kRungIdxQpskR12) << "\n";
    CHECK(s_full.successProb(kRungIdxQam64R34) > 0.9f,
          "every carrier live: 64QAM R3/4 decodes at its own clip floor");
    CHECK(s_cut.successProb(kRungIdxQam64R34) < 0.1f,
          "erased carriers stay erased at the target rung's clip");
    CHECK(s_cut.successProb(kRungIdxQpskR12) > 0.99f, "erased carriers: QPSK R1/2 still carries");
    // Per carrier the erased quarter carries no bits at any clip: the pooled MI is at most the live
    // fraction of the live carriers' MI at the target's floor.
    const double mi_cut = es::miPerBit(Modulation::QAM64, rr_cut[kRungIdxQam64R34]);
    CHECK(mi_cut <= 44.0 / 59.0 * es::miPerBit(Modulation::QAM64, gamma_target_db) + 1e-3,
          "the erased carriers add no mutual information");
}

int main(int argc, char** argv) {
    if (argc > 1 && std::string(argv[1]) == "--clipped") {
        std::cout << "=== EVM Rate Selector Tests (peak control on) ===\n";
        test_clip_carry_is_per_carrier();
        std::cout << (tests_failed == 0 ? "PASS" : "FAIL") << ": "
                  << (tests_run - tests_failed) << "/" << tests_run << " checks\n";
        return tests_failed == 0 ? 0 : 1;
    }
    std::cout << "=== EVM Rate Selector Tests ===\n";
    test_margin_is_visible_from_any_rung();
    test_effective_readings_judge_each_rung();
    test_fade_is_rung_independent();
    test_margin_moves_on_calibration_error_only();
    test_rung_margins_do_not_cancel();
    test_window_and_unmeasured_frames();
    test_climb_mode_only_takes_reliable_rungs();
    test_multi_rung_climb_needs_two_groups();
    test_flat_fading_demotion_needs_two_groups();
    test_steady_channel();
    test_thresholds_are_ordered();
    test_hold_must_pay_demotes_to_a_lower_rung_that_delivers_more();
    test_thresholds_carried_between_constellations();
    std::cout << (tests_failed == 0 ? "PASS" : "FAIL") << ": "
              << (tests_run - tests_failed) << "/" << tests_run << " checks\n";
    return tests_failed == 0 ? 0 : 1;
}
