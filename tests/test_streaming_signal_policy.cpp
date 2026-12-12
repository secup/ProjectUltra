#include "gui/modem/streaming_decoder.hpp"
#include "ofdm/frame_cfo.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp_phantom.hpp"
#include "sync/signal_policy.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/types.hpp"
#include "waveform/ofdm_chirp_waveform.hpp"
#include "ultra/dsp.hpp"

#include <cmath>
#include <algorithm>
#include <complex>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <tuple>
#include <vector>

using namespace ultra::sync::signal_policy;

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

void test_mean_abs_llr() {
    CHECK(meanAbsLLR(nullptr, 3) == 0.0f, "null LLR pointer should be safe");
    CHECK(meanAbsLLR(nullptr, 0) == 0.0f, "empty LLR span should be safe");

    const float values[] = {1.0f, -2.0f, 3.0f};
    CHECK_CLOSE(meanAbsLLR(values, 3), 2.0f, 0.0001f, "mean absolute LLR");
}

void test_future_training_start_is_deferred_not_clamped() {
    // Exact live IONOS incident (qpsk run, mac.log 41.791): the dual-chirp lock was
    // valid, but its training span started 1,341 samples after the current write head.
    // The former production branch replaced 673085 with 671744 and immediately decoded
    // unwritten samples.  The descriptor then failed despite a valid chirp acquisition.
    constexpr size_t kSearchStartAbs = 548285;
    constexpr int kTrainingOffset = 124800;
    constexpr size_t kFedAtDetection = 671744;
    constexpr size_t kTrueTrainingAbs = 673085;

    const auto future = classifyDetectedTrainingStart(
        kSearchStartAbs, kTrainingOffset, kFedAtDetection);
    CHECK(future.disposition == TrainingStartDisposition::DEFER,
          "future training must defer instead of decoding at the write head");
    CHECK(future.detected_abs == kTrueTrainingAbs,
          "deferral must preserve the detector's exact absolute training position");
    CHECK(future.samples_missing == 1341,
          "deferral must wait for exactly the missing training samples");
    CHECK(future.detected_abs != kFedAtDetection,
          "the future position must never be clamped to total_fed");

    const auto ready = classifyDetectedTrainingStart(
        kSearchStartAbs, kTrainingOffset, kTrueTrainingAbs);
    CHECK(ready.disposition == TrainingStartDisposition::READY,
          "the same preserved candidate becomes ready when training reaches the ring");
    CHECK(ready.detected_abs == kTrueTrainingAbs,
          "ready transition must not move the candidate");
    CHECK(ready.samples_missing == 0,
          "ready candidate has no missing samples");

    const auto invalid = classifyDetectedTrainingStart(
        kSearchStartAbs, -1, kFedAtDetection);
    CHECK(invalid.disposition == TrainingStartDisposition::INVALID,
          "a found result with a negative training offset is invalid");
}

void test_presync_llr_quality() {
    std::vector<float> strong(648, 2.0f);
    auto good = evaluatePreSyncLLR(strong.data(), strong.size(), 648);
    CHECK(good.count == 648, "presync LLR should cap at first CW");
    CHECK(good.near_zero_count == 0, "strong LLR should have no near-zero samples");
    CHECK_CLOSE(good.mean_abs, 2.0f, 0.0001f, "strong LLR mean");
    CHECK(!good.reject_as_false_lock, "strong LLR should not reject");

    // SHAPE gate: a low-mean but ZERO-FREE population is a weak-but-REAL signal
    // (e.g. a weak 16QAM head frame) — NOT a false lock.
    std::vector<float> weak(648, 1.0f);
    auto weak_quality = evaluatePreSyncLLR(weak.data(), weak.size(), 648);
    CHECK(!weak_quality.reject_as_false_lock,
          "weak-but-clean population must NOT reject (shape gate default)");
    // Noise IS zero-dominated — that still rejects.
    std::vector<float> noise(648, 0.05f);
    auto noise_quality = evaluatePreSyncLLR(noise.data(), noise.size(), 648);
    CHECK(noise_quality.reject_as_false_lock, "zero-dominated population must reject");

    std::vector<float> erased(648, 2.0f);
    for (size_t i = 0; i < 220; ++i) {
        erased[i] = 0.05f;
    }
    auto erasure_quality = evaluatePreSyncLLR(erased.data(), erased.size(), 648);
    CHECK(erasure_quality.reject_as_false_lock, "high near-zero fraction should reject");
    CHECK(erasure_quality.near_zero_fraction > kMaxErasureLikeFraction,
          "near-zero fraction should exceed policy limit");

    auto empty = evaluatePreSyncLLR(nullptr, 0, 648);
    CHECK(empty.reject_as_false_lock, "empty LLR quality should reject");
    CHECK(empty.near_zero_fraction == 1.0f, "empty LLR quality should be fully erasure-like");
}

void test_invalid_ofdm_lts_training() {
    CHECK(!invalidOFDMLTSTraining(false, true, 0.0f, 0.0f),
          "non-OFDM path should not apply LTS gate");
    CHECK(!invalidOFDMLTSTraining(true, false, 0.0f, 0.0f),
          "disconnected path should not apply LTS gate");
    CHECK(invalidOFDMLTSTraining(true, true,
                                 std::numeric_limits<float>::quiet_NaN(), 1.0f),
          "NaN LTS signal should reject");
    CHECK(invalidOFDMLTSTraining(true, true, 1.0f,
                                 std::numeric_limits<float>::infinity()),
          "infinite channel magnitude should reject");
    CHECK(invalidOFDMLTSTraining(true, true, 0.0005f, 0.01f),
          "both weak LTS metrics should reject");
    CHECK(!invalidOFDMLTSTraining(true, true, 0.0100f, 0.01f),
          "adequate LTS signal should not reject by itself");
    CHECK(!invalidOFDMLTSTraining(true, true, 0.0005f, 0.20f),
          "adequate channel magnitude should not reject by itself");
}

void test_light_sync_thresholds() {
    auto narrow = lightSyncThresholds(true, true, 0);
    CHECK_CLOSE(narrow.min_confidence, 0.50f, 0.0001f, "narrowband threshold");
    CHECK_CLOSE(narrow.weak_floor, 0.40f, 0.0001f, "narrowband weak floor");

    auto connected = lightSyncThresholds(false, true, 0);
    CHECK_CLOSE(connected.min_confidence, 0.52f, 0.0001f, "connected threshold");
    CHECK_CLOSE(connected.weak_floor, 0.45f, 0.0001f, "connected weak floor");

    // The warm cadence window: the WARM floor and the position gate, no weak band.
    auto warm = lightSyncThresholds(false, true, 0, true, 9600, 2176);
    CHECK(warm.narrow_expected_window, "warm expected-window threshold should report narrow mode");
    CHECK_CLOSE(warm.false_positive_window_reduction, 9600.0f / 2176.0f, 0.001f,
                "warm threshold should expose window reduction factor");
    CHECK_CLOSE(warm.min_confidence, kWarmWindowFloor, 0.0001f, "warm window takes the WARM floor");
    CHECK(warm.weak_floor == warm.min_confidence, "warm window has no weak band");
    // A reject streak does not move it (the position gate, not a relaxed bar, catches a faded LTS).
    auto warm_streak = lightSyncThresholds(false, true, 99, true, 9600, 2176);
    CHECK_CLOSE(warm_streak.min_confidence, kWarmWindowFloor, 0.0001f,
                "warm window floor is independent of the reject streak");
    // The floor stands above the score's noise ceiling in the window: the noise law (worst case,
    // noise as narrow as the signal) at the connected search's false-lock budget, wideband grid
    // (n_sym = 59 carriers x 1120 / 1024 samples; the candidate span 2176 = 1.94 symbols).
    const double budget = connectedSearchPassFalseLockBudget(4800, 48000.0);
    const float wide_noise_ceiling =
        ltsPairNoiseThreshold(59.0 * 1120.0 / 1024.0, 2176.0 / 1120.0, budget);
    CHECK(wide_noise_ceiling > 0.40f && wide_noise_ceiling < kWarmWindowFloor,
          "wideband: the WARM floor sits just above the window's noise ceiling (~0.44)");

    // The 500 Hz grid's group start is descriptor-located too (BUG-NARROW-WARM-GROUP-START-COLD-GATE):
    // the WARM floor and the position gate, not a cold gate.
    auto narrow_warm = lightSyncThresholds(true, true, 0, true, 9600, 2176);
    CHECK(narrow_warm.narrow_expected_window, "500 Hz warm window must enable the position gate");
    CHECK_CLOSE(narrow_warm.min_confidence, kWarmWindowFloor, 0.0001f,
                "500 Hz group start takes the WARM floor");

    auto disconnected = lightSyncThresholds(false, false, 0);
    CHECK_CLOSE(disconnected.min_confidence, 0.65f, 0.0001f, "disconnected threshold");
    CHECK_CLOSE(disconnected.weak_floor, 0.55f, 0.0001f, "disconnected weak floor");

    auto relaxed = lightSyncThresholds(false, true, 5);
    CHECK_CLOSE(relaxed.min_confidence, 0.50f, 0.0001f, "reject streak should relax threshold");

    auto floor = lightSyncThresholds(false, true, 99);
    CHECK_CLOSE(floor.min_confidence, 0.40f, 0.0001f, "relaxation should have a hard floor");
    CHECK_CLOSE(floor.weak_floor, 0.35f, 0.0001f,
                "long reject streak should enable connected OFDM rescue floor");
}

// BUG-LIGHT-SYNC-THRESHOLD-BY-MODULATION (docs/ARCHITECTURE_PLAN.md B9): the light-LTS acceptance
// rule a connected decoder applies is the same for every OFDM rung. The statistic is the score of
// the light LTS - a Zadoff-Chu pair on every carrier, the same whatever the data constellation - so
// neither its noise law (ltsPairNoiseExceedance: occupied band, symbol time, window) nor its value
// on a real frame (the LTS's SNR, the channel) depends on the rung. The decoder keyed the rule on
// "QPSK or BPSK": 8PSK-64QAM, coherent like QPSK (the OFDM band has carried no differential rung
// since 2026-12-05), took the deleted differential rung's arm - in the warm window a floor of 0.52
// narrowed by sqrt(window ratio) to 0.25, under the window's noise ceiling (~0.44 wideband), so a
// dense-rung frame whose LTS sat in a fade was placed at a noise peak instead of the predicted
// position (the WARM position gate). Through the production decoder, every OFDM modulation on both
// grids: the warm window takes the WARM floor with no weak band, and a cold window the connected
// rule the full-anchor fallback applies to every frame.
void test_light_sync_thresholds_same_for_every_rung() {
    using ultra::CodeRate;
    using ultra::Modulation;
    using ultra::ModemConfig;
    using ultra::protocol::WaveformMode;
    // The warm cadence plan's candidate span (frame_arrival_policy::planWarmSearchWindow: +-20 ms
    // plus the slack), both grids.
    constexpr size_t kWarmCandidateSpan = 2 * 960 + 256;
    const Modulation mods[] = {Modulation::BPSK,  Modulation::QPSK,  Modulation::QAM8,
                               Modulation::QAM16, Modulation::QAM32, Modulation::QAM64};
    const auto expect = [](bool cond, const std::string& msg) {
        ++tests_run;
        if (!cond) {
            ++tests_failed;
            std::cout << "FAIL: " << msg << "\n";
        }
    };
    for (const bool narrow : {false, true}) {
        const WaveformMode mode = narrow ? WaveformMode::OFDM_NARROW : WaveformMode::OFDM_CHIRP;
        for (const Modulation mod : mods) {
            const CodeRate rate = CodeRate::R2_3;
            ModemConfig cfg =
                narrow ? ultra::presets::narrowbandOFDM() : ultra::presets::balanced();
            cfg.modulation = mod;
            cfg.code_rate = rate;
            cfg.use_pilots = true;
            cfg.pilot_spacing = ultra::ofdm_link_adaptation::recommendedPilotSpacing(mod, rate);
            ultra::gui::StreamingDecoder decoder;
            decoder.setConnectedOFDMMode(mode, cfg, mod, rate);
            const std::vector<float> quiet(4800, 0.0f);
            decoder.feedAudio(quiet);
            decoder.processBuffer();  // the owner applies the connected mode
            const std::string label = std::string(narrow ? "500 Hz " : "wideband ") +
                                      ultra::modulationToString(mod);
            expect(decoder.isConnected() && decoder.getModulation() == mod,
                   label + ": the decoder runs the session's rung");

            const auto warm = decoder.connectedLightSyncThresholds(true, kWarmCandidateSpan);
            expect(warm.narrow_expected_window,
                   label + " warm window: the WARM position gate is armed");
            expect(std::abs(warm.min_confidence - kWarmWindowFloor) <= 1e-4f,
                   label + " warm window: the WARM floor " +
                       std::to_string(kWarmWindowFloor) + ", got " +
                       std::to_string(warm.min_confidence));
            expect(warm.weak_floor == warm.min_confidence,
                   label + " warm window: no weak-accept band (the position gate is the fallback)");

            const auto cold = decoder.connectedLightSyncThresholds(false, 0);
            // The full-anchor fallback's rule (SyncController::detectFullAnchorFallback): the one
            // a frame of unknown rung gets.
            const auto fallback = lightSyncThresholds(narrow, true, 0);
            expect(!cold.narrow_expected_window, label + " cold window: no position gate");
            expect(std::abs(cold.min_confidence - fallback.min_confidence) <= 1e-4f &&
                       std::abs(cold.weak_floor - fallback.weak_floor) <= 1e-4f,
                   label + " cold window: the connected rule " +
                       std::to_string(fallback.min_confidence) + ", got " +
                       std::to_string(cold.min_confidence));
        }
    }
}

void test_light_sync_decision() {
    LightSyncThresholds thresholds{0.52f, 0.45f};

    auto not_found = evaluateLightSyncCandidate(false, 0.0f, true, 7, thresholds);
    CHECK(!not_found.found, "not-found input should stay not found");
    CHECK(not_found.next_reject_streak == 7, "not-found input should preserve reject streak");

    auto strong = evaluateLightSyncCandidate(true, 0.80f, true, 7, thresholds);
    CHECK(strong.found, "strong candidate should be accepted");
    CHECK(!strong.weak_accept, "strong candidate should not be weak accept");
    CHECK(strong.next_reject_streak == 0, "strong candidate should clear reject streak");

    auto rejected = evaluateLightSyncCandidate(true, 0.43f, true, 0, thresholds);
    CHECK(!rejected.found, "low-correlation candidate should reject");
    CHECK(rejected.rejected, "low-correlation candidate should set rejected flag");
    CHECK(rejected.next_reject_streak == 1, "rejection should increment streak");

    auto weak = evaluateLightSyncCandidate(true, 0.46f, true, 3, thresholds);
    CHECK(weak.found, "weak candidate should be accepted after reject streak");
    CHECK(weak.weak_accept, "weak candidate should report weak accept");
    CHECK(weak.next_reject_streak == 1, "weak accept should decay reject streak");

    auto rescued = evaluateLightSyncCandidate(
        true, 0.36f, true, 8,
        lightSyncThresholds(false, true, 8));
    CHECK(rescued.found, "late connected OFDM rescue candidate should be accepted");
    CHECK(rescued.weak_accept, "late connected OFDM rescue should report weak accept");

    // The warm window has no weak band (weak_floor == min_confidence): a sub-floor candidate is
    // rejected whatever the streak, and the WARM position gate places the frame instead.
    auto warm = evaluateLightSyncCandidate(true, 0.47f, true, 10,
                                           lightSyncThresholds(false, true, 10, true, 9600, 2176));
    CHECK(!warm.found, "warm window: no weak accept below the WARM floor");
    CHECK(warm.rejected, "warm window: a sub-floor candidate is rejected");
    CHECK(warm.next_reject_streak == 11, "warm-window rejection should increment streak");
}

void test_cfo_drift_limit() {
    // High-correlation (trusted) chirps: behaviour is the original drift clamp.
    constexpr float kHi = 1.0f;
    auto disconnected = limitConnectedCFODrift(false, 10.0f, 1.0f, kHi, /*established=*/true);
    CHECK(!disconnected.clamped, "disconnected trusted CFO should not clamp");
    CHECK_CLOSE(disconnected.accepted_cfo, 10.0f, 0.0001f, "disconnected CFO accepted");

    auto unknown = limitConnectedCFODrift(true, 10.0f, 0.0f, kHi, /*established=*/false);
    CHECK(!unknown.clamped, "near-zero known + trusted chirp should not clamp");
    CHECK_CLOSE(unknown.accepted_cfo, 10.0f, 0.0001f, "unknown CFO accepted");

    auto small_drift = limitConnectedCFODrift(true, 10.9f, 10.0f, kHi, true);
    CHECK(!small_drift.clamped, "small CFO drift should not clamp");
    CHECK_CLOSE(small_drift.accepted_cfo, 10.9f, 0.0001f, "small drift accepted");

    auto large_drift = limitConnectedCFODrift(true, 12.0f, 10.0f, kHi, true);
    CHECK(large_drift.clamped, "large CFO drift should clamp");
    CHECK_CLOSE(large_drift.accepted_cfo, 10.0f, 0.0001f, "large drift should use known CFO");
    CHECK_CLOSE(large_drift.diff_hz, 2.0f, 0.0001f, "CFO diff telemetry");

    // Low-confidence (fade-jittered) chirp against an ESTABLISHED (measured) value: a large jump is
    // rejected to it at every stage, including the pre-connect PING.
    auto phantom_ping = limitConnectedCFODrift(false, 9.7f, 7.3f, 0.73f, /*established=*/true);
    CHECK(phantom_ping.clamped, "low-corr phantom must clamp to an established value");
    CHECK_CLOSE(phantom_ping.accepted_cfo, 7.3f, 0.0001f, "phantom rejected to the measured value");

    // Real dial offset: an UNESTABLISHED tracker holds the default 0 Hz, which is not
    // a measurement. A low-confidence chirp must NOT be replaced by it: that turns a correct
    // 7.3 Hz reading into a 7.3 Hz error on 27/48 Good@20 frames (62.5 % FER vs 4.2 %). A phantom
    // in an accepted chirp is corrected by the first OFDM frame's LTS (uncertified prior).
    auto unestablished = limitConnectedCFODrift(true, 7.3f, 0.0f, 0.80f, /*established=*/false);
    CHECK(!unestablished.clamped, "unestablished tracker accepts even a low-corr chirp");
    CHECK_CLOSE(unestablished.accepted_cfo, 7.3f, 0.0001f, "real dial offset kept");

    // Genuine first acquisition: a clean high-corr chirp with a large real dial offset is accepted
    // (no established CFO to clamp to, and the chirp is trusted).
    auto real_acq = limitConnectedCFODrift(false, 30.0f, 0.0f, 0.95f, /*established=*/false);
    CHECK(!real_acq.clamped, "trusted large real CFO at acquisition must be accepted");
    CHECK_CLOSE(real_acq.accepted_cfo, 30.0f, 0.0001f, "real dial offset acquired");
}

void test_connected_anchor_cfo_seed() {
    // BUG-ANCHOR-CFO-KILL: once pilot-refined, the connected full-anchor keeps the
    // warm CFO whatever the chirp reads.
    // (1) The sticky-G13 sub-clamp phantom: known +0.20, chirp -0.20, corr 0.94 —
    //     the drift clamp passes it (diff 0.4 < 1.0); the seed must reject it.
    auto g13 = connectedAnchorCFOSeed(-0.20f, 0.20f, 0.94f, /*pilot_seeded=*/true, true);
    CHECK(g13.used_warm, "seeded anchor must keep warm CFO");
    CHECK_CLOSE(g13.accepted_cfo, 0.20f, 0.0001f, "sub-clamp phantom rejected to warm");

    // (2) The >1 Hz high-corr blind spot: known ~0 (unestablished), chirp -1.15,
    //     corr 0.90 — the drift clamp accepts it (no established CFO); the seed must not.
    auto blind = connectedAnchorCFOSeed(-1.15f, 0.0f, 0.90f, true, true);
    CHECK(blind.used_warm, "seeded anchor rejects the high-corr unestablished phantom");
    CHECK_CLOSE(blind.accepted_cfo, 0.0f, 0.0001f, "phantom rejected to warm 0");

    // (3) NOT pilot-seeded: cold rules — a trusted large real CFO is accepted.
    auto cold = connectedAnchorCFOSeed(3.0f, 0.0f, 0.95f, /*pilot_seeded=*/false, false);
    CHECK(!cold.used_warm, "unseeded anchor keeps cold chirp trust");
    CHECK_CLOSE(cold.accepted_cfo, 3.0f, 0.0001f, "cold acquisition CFO accepted");

    // (4) NOT pilot-seeded + low-confidence phantom against a MEASURED value: the clamp bites.
    auto cold_phantom = connectedAnchorCFOSeed(9.7f, 7.3f, 0.73f, false, /*established=*/true);
    CHECK(!cold_phantom.used_warm, "unseeded path is the cold arm");
    CHECK_CLOSE(cold_phantom.accepted_cfo, 7.3f, 0.0001f,
                "low-corr phantom clamped to the measured value on the cold arm");
    // (5) NOT pilot-seeded, NOTHING measured yet (fresh tracker): the chirp is the only
    //     information and is accepted even at low correlation.
    auto cold_fresh = connectedAnchorCFOSeed(7.3f, 0.0f, 0.73f, false, /*established=*/false);
    CHECK_CLOSE(cold_fresh.accepted_cfo, 7.3f, 0.0001f,
                "fresh tracker keeps the low-corr chirp instead of the default 0 Hz");
}

// INV-CFO-FRAME-001: one OFDM frame's CFO reading (frame_cfo::read) and its store (no clamp).
void test_pilot_cfo_update() {
    using ultra::frame_cfo::read;
    auto measured = [](double cpe_hz, double cpe_sigma, int symbols, double lts_sigma) {
        ultra::cpe_cfo::FrameMeasurement m;
        m.cpe.cfo_hz = cpe_hz;
        m.cpe.sigma_hz = cpe_sigma;
        m.cpe.symbols = symbols;
        m.lts_sigma_hz = lts_sigma;
        return m;
    };
    // A slope that reads an error is added to the demodulation CFO, and certifies (finer than the
    // LTS pair, applied).
    const auto moved = read(measured(0.30, 0.05, 28, 0.40), 7.0);
    CHECK(moved.slope_applied, "a 6-sigma slope reads an error");
    CHECK_CLOSE(static_cast<float>(moved.cfo_hz), 7.30f, 1e-5f, "the frame's CFO: demodulation + slope");
    CHECK(moved.certifies, "a slope finer than the LTS pair, applied, certifies");
    // Inside the 3-sigma band: the demodulation CFO, confirmed.
    const auto quiet = read(measured(0.05, 0.05, 28, 0.40), 7.0);
    CHECK(!quiet.slope_applied, "a 1-sigma slope reads no error");
    CHECK_CLOSE(static_cast<float>(quiet.cfo_hz), 7.0f, 1e-5f, "the demodulation CFO stands");
    CHECK(quiet.certifies, "a slope inside 3 sigma confirms the value");
    // Between 3 sigma and the small-sample t threshold (7 symbols, t(5) ~ 5.2): neither.
    const auto between = read(measured(0.60, 0.16, 7, 0.40), -6.60);
    CHECK(!between.slope_applied && !between.certifies,
          "a 3.75-sigma slope over 7 symbols neither corrects nor certifies");
    // A slope coarser than the LTS pair, or one whose unwrap may have slipped, proves nothing.
    CHECK(!read(measured(0.10, 0.50, 28, 0.40), 7.0).certifies,
          "a slope coarser than the LTS pair does not certify");
    const auto slipped = read(measured(2.0, std::numeric_limits<double>::infinity(), 72, 0.40), 7.0);
    CHECK(!slipped.slope_applied && !slipped.certifies && slipped.cfo_hz == 7.0,
          "a slipped slope (sigma inf) is no reading");

    // The store: absolute, no clamp, idempotent, a non-finite reading stores nothing.
    ultra::sync::CFOTracker tracker;
    tracker.store(10.0f);
    CHECK_CLOSE(tracker.ingestPilotCfo(13.5f), 13.5f, 1e-5f,
                "a 3.5 Hz move is stored whole (the 2 Hz clamp is gone, B5)");
    CHECK_CLOSE(tracker.ingestPilotCfo(13.5f), 13.5f, 1e-5f,
                "the same frame read twice stores one value, never two moves");
    CHECK_CLOSE(tracker.ingestPilotCfo(std::numeric_limits<float>::quiet_NaN()), 13.5f, 1e-5f,
                "a non-finite reading stores nothing");
}

void test_burst_outcome_cfo_reconciliation() {
    using ultra::sync::CFOTracker;
    using Action = CFOTracker::BurstOutcomeAction;

    // Exact MPG@20 failure: the descriptor/control frame proved +0.05 Hz, but
    // fade-corrupted pilot feedback late in a partially decoded group walked
    // the mutable tracker to -0.79 Hz. The partial verdict must restore the
    // proven value before the next anchor or synchronous retry callback.
    CFOTracker tracker;
    tracker.store(0.05f);
    CHECK(tracker.applyBurstDecodeOutcome(8, 8) == Action::CERTIFIED,
          "all-good burst should certify the current CFO");
    CHECK(tracker.pilotSeeded(), "all-good burst should arm warm CFO");

    tracker.store(-0.79f);
    CHECK(tracker.applyBurstDecodeOutcome(2, 8) == Action::ROLLED_BACK_WARM,
          "partial burst should roll mutable CFO back to the proven snapshot");
    CHECK_CLOSE(tracker.tracked(), 0.05f, 0.0001f,
                "partial burst should restore the exact certified CFO");
    CHECK(tracker.pilotSeeded(),
          "partial rollback should preserve an existing warm certificate");
    const auto next_anchor = connectedAnchorCFOSeed(
        0.20f, tracker.tracked(), 0.79f, tracker.pilotSeeded(), tracker.established());
    CHECK_CLOSE(next_anchor.accepted_cfo, 0.05f, 0.0001f,
                "next connected anchor should consume the restored warm CFO");

    tracker.store(-0.79f);
    CHECK(tracker.applyBurstDecodeOutcome(0, 7) == Action::ROLLED_BACK_COLD,
          "zero-good burst should restore the proven reference and revoke warm CFO");
    CHECK_CLOSE(tracker.tracked(), 0.05f, 0.0001f,
                "zero-good burst must not leave poison as the cold chirp reference");
    CHECK(!tracker.pilotSeeded(), "zero-good burst should force cold re-acquisition");

    // No prior proof: a partial group cannot create a certificate from its own
    // ambiguous residual history. It must also clear the numeric reference: a
    // >1 Hz pilot walk would otherwise clamp the next connected-cold chirp back
    // to poison.
    CFOTracker fresh;
    fresh.store(2.75f);
    CHECK(fresh.applyBurstDecodeOutcome(1, 2) == Action::REVOKED,
          "partial burst without a snapshot should remain cold");
    CHECK_CLOSE(fresh.tracked(), 0.0f, 0.0001f,
                "partial burst without proof should clear its unproven CFO reference");
    CHECK(!fresh.pilotSeeded(),
          "partial burst without proof must not manufacture a warm certificate");

    CFOTracker no_snapshot_crater;
    no_snapshot_crater.store(-2.75f);
    CHECK(no_snapshot_crater.applyBurstDecodeOutcome(0, 8) == Action::REVOKED,
          "zero-good burst without a snapshot should remain cold");
    CHECK_CLOSE(no_snapshot_crater.tracked(), 0.0f, 0.0001f,
                "zero-good burst without proof should clear the cold-clamp reference");

    CFOTracker no_snapshot_abort;
    no_snapshot_abort.store(2.75f);
    CHECK(no_snapshot_abort.reconcileUncertainBurstEnd() == Action::REVOKED,
          "uncertain burst without a snapshot should remain cold");
    CHECK_CLOSE(no_snapshot_abort.tracked(), 0.0f, 0.0001f,
                "uncertain burst without proof should clear the cold-clamp reference");

    // BUG-CFO-REVOKE-TO-ZERO: with no certificate yet, every revoke path falls back to the
    // session's handshake measurement (setSessionReference), uncertified and cold — never to
    // the 0 Hz default that left a 7.3 Hz link permanently outside the LTS correction bound.
    for (int path = 0; path < 3; ++path) {
        CFOTracker session;
        session.store(7.40f);
        session.setSessionReference(7.40f);
        session.store(11.9f);  // a pilot walk that must not survive
        const Action a = path == 0 ? session.reconcileUncertainBurstEnd()
                       : path == 1 ? session.applyBurstDecodeOutcome(0, 8)
                                   : session.applyBurstDecodeOutcome(1, 2);
        CHECK(a == Action::RESTORED_SESSION_REFERENCE,
              "no certificate: revoke restores the session reference");
        CHECK_CLOSE(session.tracked(), 7.40f, 0.0001f,
                    "the handshake CFO, not 0 Hz and not the pilot walk");
        CHECK(session.established() && !session.pilotSeeded(),
              "restored reference is information (established) but not warm proof");
    }
    {
        CFOTracker certified_wins;
        certified_wins.setSessionReference(7.40f);
        certified_wins.store(7.10f);
        certified_wins.applyBurstDecodeOutcome(8, 8);  // certifies 7.10
        certified_wins.store(3.0f);
        CHECK(certified_wins.reconcileUncertainBurstEnd() == Action::ROLLED_BACK_WARM,
              "a delivered-group certificate takes precedence over the session reference");
        CHECK_CLOSE(certified_wins.tracked(), 7.10f, 0.0001f, "certified value restored");
        certified_wins.reset();
        certified_wins.store(5.0f);
        CHECK(certified_wins.reconcileUncertainBurstEnd() == Action::REVOKED,
              "reset clears the session reference with the certificate");
        CHECK_CLOSE(certified_wins.tracked(), 0.0f, 0.0001f, "no reference left: 0 Hz default");
        CFOTracker nan_ref;
        nan_ref.setSessionReference(std::numeric_limits<float>::quiet_NaN());
        nan_ref.store(2.0f);
        CHECK(nan_ref.reconcileUncertainBurstEnd() == Action::REVOKED,
              "a non-finite reference is ignored");
    }

    // BUG-SESSION-CFO-SINGLE-CHIRP: until a certificate, the session reference is the median of the
    // session's trusted chirp readings, not the first. TNC ITU Good 15 dB: a 5.95 Hz handshake
    // phantom on a 7.30 Hz link, three 7.30 Hz anchors rejected back to it, 250 s without OFDM.
    {
        CFOTracker phantom_seed;
        phantom_seed.store(5.95f);
        phantom_seed.setSessionReference(5.95f);
        phantom_seed.noteTrustedChirp(7.30f, 0.88f);
        CHECK(phantom_seed.applyBurstDecodeOutcome(0, 4) == Action::RESTORED_SESSION_REFERENCE,
              "a 0/N group restores the session reference");
        CHECK_CLOSE(phantom_seed.tracked(), 7.30f, 0.0001f,
                    "two readings that disagree: the newer one, not the handshake's");
        phantom_seed.store(5.95f);
        phantom_seed.noteTrustedChirp(7.30f, 0.98f);
        CHECK_CLOSE(phantom_seed.sessionReferenceCfoHz(), 7.30f, 0.0001f,
                    "three readings: the median outvotes the phantom");
        CHECK_CLOSE(phantom_seed.seedFromChirpConnectedAnchor(7.30f, 0.98f, "test"), 7.30f, 0.0001f,
                    "an uncertified tracker no longer clamps a majority chirp back to the phantom");
        phantom_seed.noteTrustedChirp(5.0f, 0.90f);  // a new phantom on the anchor in hand
        CHECK_CLOSE(phantom_seed.seedFromChirpConnectedAnchor(5.0f, 0.90f, "test"), 7.30f, 0.0001f,
                    "and a single phantom chirp is clamped to the majority");
        phantom_seed.noteTrustedChirp(-40.0f, 0.50f);
        CHECK(phantom_seed.chirpReadingCount() == 4, "a weak lock does not vote");
        // Certified: the warm value wins over any chirp majority (BUG-ANCHOR-CFO-KILL).
        phantom_seed.store(7.32f);
        phantom_seed.applyBurstDecodeOutcome(4, 4);
        phantom_seed.noteTrustedChirp(6.0f, 0.95f);
        phantom_seed.noteTrustedChirp(6.0f, 0.95f);
        phantom_seed.noteTrustedChirp(6.0f, 0.95f);
        CHECK_CLOSE(phantom_seed.seedFromChirpConnectedAnchor(6.0f, 0.95f, "test"), 7.32f, 0.0001f,
                    "a certified tracker keeps its warm value");
        phantom_seed.reset();
        CHECK(phantom_seed.chirpReadingCount() == 0 &&
                  !std::isfinite(phantom_seed.sessionReferenceCfoHz()),
              "reset clears the readings with the reference");
    }
    {
        // Two readings cannot outvote each other: the clamp keeps the tracked value.
        CFOTracker two;
        two.store(7.30f);
        two.setSessionReference(7.30f);
        two.noteTrustedChirp(5.0f, 0.90f);
        CHECK_CLOSE(two.seedFromChirpConnectedAnchor(5.0f, 0.90f, "test"), 7.30f, 0.0001f,
                    "two readings: the connected clamp keeps the tracked value");
    }

    // A historical snapshot may still be useful numerically after 0/N revoked
    // warm trust, but restoring it must not silently re-certify it.
    CFOTracker historical;
    historical.store(0.05f);
    historical.applyBurstDecodeOutcome(8, 8);
    historical.applyBurstDecodeOutcome(0, 8);
    historical.store(-0.79f);
    CHECK(historical.applyBurstDecodeOutcome(1, 2) == Action::ROLLED_BACK_COLD,
          "partial burst may restore the last historical proven value");
    CHECK_CLOSE(historical.tracked(), 0.05f, 0.0001f,
                "historical rollback should restore the proven numeric CFO");
    CHECK(!historical.pilotSeeded(),
          "historical rollback must preserve the revoked cold state");

    // Unknown terminal: restore the numeric snapshot, but preserve whether that
    // snapshot was still trusted before the ambiguous receive attempt.
    CFOTracker uncertain;
    uncertain.store(0.05f);
    uncertain.applyBurstDecodeOutcome(8, 8);
    uncertain.store(-0.79f);
    CHECK(uncertain.reconcileUncertainBurstEnd() == Action::ROLLED_BACK_WARM,
          "uncertain abort should restore and preserve prior warm proof");
    CHECK_CLOSE(uncertain.tracked(), 0.05f, 0.0001f,
                "uncertain abort should discard mutable pilot walk");
    CHECK(uncertain.pilotSeeded(),
          "uncertain abort must not revoke unrelated prior proof");

    // Malformed outcomes fail closed, and reset atomically clears both the warm
    // flag and historical snapshot.
    uncertain.store(-0.79f);
    CHECK(uncertain.applyBurstDecodeOutcome(9, 8) == Action::ROLLED_BACK_COLD,
          "invalid decoded count should restore the snapshot and fail cold");
    CHECK(!uncertain.pilotSeeded(), "invalid outcome must revoke warm trust");
    uncertain.reset();
    uncertain.store(-0.79f);
    CHECK(uncertain.applyBurstDecodeOutcome(1, 2) == Action::REVOKED,
          "reset must clear the historical certificate transactionally");

    // Non-finite estimates can never become a warm anchor or replace a finite
    // tracked reference.
    CFOTracker finite;
    finite.store(0.05f);
    finite.applyBurstDecodeOutcome(8, 8);
    finite.store(std::numeric_limits<float>::quiet_NaN());
    CHECK_CLOSE(finite.tracked(), 0.05f, 0.0001f,
                "non-finite store should retain the finite tracked CFO");
    CHECK(!finite.pilotSeeded(), "non-finite store should revoke warm trust");
}

}  // namespace

// BUG-WEAK-CHIRP-ESTABLISHES-CFO: a sub-threshold first chirp is provisional - the next clean chirp
// replaces it instead of being clamped back to it; an established value is never overwritten by one.
void test_weak_chirp_does_not_establish() {
    using ultra::sync::CFOTracker;
    CFOTracker t;
    t.storeProvisional(-52.15f);
    CHECK(!t.established(), "a provisional value does not establish the tracker");
    // What seedFromChirp decides with the tracker's state (cfo_tracker.cpp).
    const auto d = ultra::sync::signal_policy::limitConnectedCFODrift(
        /*connected=*/true, 7.3f, t.tracked(), 0.80f, t.established());
    const float next = d.accepted_cfo;
    CHECK_CLOSE(next, 7.3f, 1e-3f, "the next clean chirp is accepted, not clamped to -52 Hz");
    t.store(next);
    t.storeProvisional(-40.0f);
    CHECK_CLOSE(t.tracked(), 7.3f, 1e-3f, "weak evidence never overwrites a measurement");
}

// INV-CFO-007: beyond the chirp's multipath phantom bound a reading is a false peak or a real change
// of the link's frequency. On air (20m, 2026-12-01) a web SDR's clock correction moved the link from
// +73 to -18 Hz and the clamp held +73 for every later chirp (corr ~0.5 < 0.85): all data lost.
void test_cfo_step() {
    using ultra::sync::CFOTracker;
    // The wideband chirp's computed phantom bound (INV-CFO-PHANTOM-001; test_chirp_phantom pins
    // every geometry against a reference and the detector).
    const float bound = ultra::sync::widebandChirpPhantomBoundHz();
    CHECK(bound > 4.8f && bound < 5.0f, "wideband chirp phantom bound ~4.9 Hz");
    {
        CFOTracker t;  // a certified session at +73 Hz, then the link moves to -18 Hz
        t.store(73.2f);
        t.setSessionReference(73.2f);
        t.applyBurstDecodeOutcome(4, 4);
        CHECK_CLOSE(t.seedFromChirp(-13.7f, 0.51f, true, "test", bound), 73.2f, 1e-4f,
                    "connected: one reading beyond the bound is held");
        CHECK_CLOSE(t.seedFromChirp(-13.9f, 0.54f, true, "test", bound), -13.9f, 1e-4f,
                    "the next agreeing reading proves the step");
        CHECK(!t.pilotSeeded(), "the old certificate is dropped");
        CHECK_CLOSE(t.tracked(), -13.9f, 1e-4f, "the tracker holds the new value");
        CHECK_CLOSE(t.sessionReferenceCfoHz(), -13.9f, 1e-4f, "and so does the session reference");
        CHECK_CLOSE(t.seedFromChirp(-16.0f, 0.5f, true, "test", bound), -13.9f, 1e-4f,
                    "a phantom-sized wobble after the step is clamped to the new value");
    }
    {
        CFOTracker t;  // false peaks: random, they do not agree
        t.store(7.3f);
        t.setSessionReference(7.3f);
        CHECK_CLOSE(t.seedFromChirp(40.0f, 0.4f, true, "test", bound), 7.3f, 1e-4f, "held");
        CHECK_CLOSE(t.seedFromChirp(-60.0f, 0.4f, true, "test", bound), 7.3f, 1e-4f,
                    "two readings that disagree prove nothing");
        CHECK_CLOSE(t.seedFromChirp(7.4f, 0.4f, true, "test", bound), 7.4f, 1e-4f,
                    "a reading at the tracked value passes");
        CHECK_CLOSE(t.seedFromChirp(-60.5f, 0.4f, true, "test", bound), 7.3f, 1e-4f,
                    "a good reading in between clears the waiting one: no step from stale evidence");
        CHECK_CLOSE(t.tracked(), 7.3f, 1e-4f, "the tracked value is untouched");
    }
    {
        CFOTracker t;  // phantoms (inside the bound) are still clamped, forever
        t.store(7.3f);
        t.setSessionReference(7.3f);
        CHECK_CLOSE(t.seedFromChirp(5.0f, 0.5f, true, "test", bound), 7.3f, 1e-4f, "phantom clamped");
        CHECK_CLOSE(t.seedFromChirp(5.0f, 0.5f, true, "test", bound), 7.3f, 1e-4f,
                    "repeated phantoms never step");
    }
    {
        CFOTracker t;  // an idle receiver: the last frame may have been another station
        t.store(73.2f);
        const float taken = t.seedFromChirp(-18.0f, 0.5f, false, "test", bound);
        CHECK_CLOSE(taken, -18.0f, 1e-4f, "idle: a reading beyond the bound is taken at once");
        t.store(taken);  // the caller stores the accepted value (streaming_sync_acquisition.cpp)
        CHECK_CLOSE(t.seedFromChirp(-16.0f, 0.5f, false, "test", bound), -18.0f, 1e-4f,
                    "idle: a phantom-sized low-confidence jump is still clamped");
    }
    {
        CFOTracker t;  // the connected OFDM full anchor: a certified warm value
        t.store(7.32f);
        t.applyBurstDecodeOutcome(4, 4);
        CHECK_CLOSE(t.seedFromChirpConnectedAnchor(-20.0f, 0.9f, "test", bound), 7.32f, 1e-4f,
                    "anchor: one reading beyond the bound is held");
        CHECK_CLOSE(t.seedFromChirpConnectedAnchor(-20.3f, 0.9f, "test", bound), -20.3f, 1e-4f,
                    "anchor: the second agreeing reading moves the warm value");
        CHECK(!t.pilotSeeded(), "anchor step drops the certificate");
        CHECK_CLOSE(t.seedFromChirpConnectedAnchor(-22.5f, 0.9f, "test", bound), -20.3f, 1e-4f,
                    "anchor: back to the phantom rules around the new value");
    }
    {
        CFOTracker t;  // a frame decoded at its own chirp's reading proves the step at once
        t.store(73.2f);
        t.setSessionReference(73.2f);
        t.applyBurstDecodeOutcome(4, 4);
        t.adoptDecodedStep(-18.0f);
        CHECK_CLOSE(t.tracked(), -18.0f, 1e-4f, "decoded step: tracked");
        CHECK_CLOSE(t.sessionReferenceCfoHz(), -18.0f, 1e-4f, "decoded step: session reference");
        CHECK(!t.pilotSeeded(), "decoded step: no certificate from before the step");
        CHECK_CLOSE(t.seedFromChirp(-16.0f, 0.5f, true, "test", bound), -18.0f, 1e-4f,
                    "decoded step: the next phantom is clamped to the new value");
        t.adoptDecodedStep(std::numeric_limits<float>::quiet_NaN());
        CHECK_CLOSE(t.tracked(), -18.0f, 1e-4f, "a non-finite step is ignored");
    }
}

// BUG-NARROW-FIRST-ANCHOR-FALSE-FALLBACK: the light-LTS score's noise law and the group-start
// significance threshold it gives. Pinned against detectDataSync itself on noise confined to the
// signal's occupied band (the worst case, an IF filter as narrow as the signal): the law has no
// fitted parameter, so a change in the detector's statistic shows up here.
void test_lts_pair_noise_law() {
    const double budget = connectedSearchPassFalseLockBudget(4800, 48000.0);
    CHECK_CLOSE(budget, 0.1 / 3600.0, 1e-12, "one false group start per hour of 100 ms passes");

    // The tail falls with t and the threshold meets the budget exactly.
    const double n_narrow = 21.0 * 2240.0 / 2048.0;  // 500 Hz: carriers x (FFT + CP) / FFT
    const double n_wide = 59.0 * 1120.0 / 1024.0;
    const float t_narrow = ltsPairNoiseThreshold(n_narrow, 8.0, budget);
    const float t_wide = ltsPairNoiseThreshold(n_wide, 8.0, budget);
    CHECK(std::abs(t_narrow - 0.705f) < 0.01f && std::abs(t_wide - 0.461f) < 0.01f,
          "threshold at one per hour: 500 Hz ~0.70, wideband ~0.46 (got " +
              std::to_string(t_narrow) + ", " + std::to_string(t_wide) + ")");
    CHECK(ltsPairNoiseExceedance(t_narrow, n_narrow, 8.0) <= budget * 1.0001 &&
              ltsPairNoiseExceedance(t_narrow - 0.01, n_narrow, 8.0) > budget,
          "the threshold is the smallest score inside the budget");
    CHECK(ltsPairNoiseThreshold(n_narrow, 8.0, budget * 100.0) < t_narrow &&
              ltsPairNoiseThreshold(n_narrow, 16.0, budget) > t_narrow,
          "a looser budget lowers it, a wider search raises it");

    for (const auto& [name, cfg, probe] :
         {std::tuple<const char*, ultra::ModemConfig, float>{"500 Hz", ultra::presets::narrowbandOFDM(), 0.50f},
          std::tuple<const char*, ultra::ModemConfig, float>{"wideband", ultra::presets::balanced(), 0.30f}}) {
        ultra::OFDMChirpWaveform w(cfg);
        const int sym = w.getSamplesPerSymbol();
        const double n_sym = static_cast<double>(cfg.num_carriers) * sym / cfg.fft_size;
        CHECK_CLOSE(w.groupStartMarkerNoiseThreshold(budget),
                    ltsPairNoiseThreshold(n_sym, ultra::OFDMChirpWaveform::kDataSyncSearchSymbols,
                                          budget),
                    1e-6, std::string(name) + ": the waveform's threshold is the law over its geometry");

        // Noise in the occupied band: a whole search region plus the LTS pair per pass, rounded
        // up to the FFT's power of two (the search region is the detector's, not the window's).
        size_t len = 1;
        while (len < static_cast<size_t>(sym) *
                         (ultra::OFDMChirpWaveform::kDataSyncSearchSymbols + 3)) {
            len *= 2;
        }
        const double fs = 48000.0, bin = fs / cfg.fft_size;
        const double lo = cfg.center_freq - (cfg.num_carriers / 2 + 0.5) * bin;
        const double hi = cfg.center_freq + ((cfg.num_carriers + 1) / 2 + 0.5) * bin;
        std::mt19937 rng(7);
        std::normal_distribution<float> gauss(0.0f, 1.0f);
        ultra::FFT fft(len);
        std::vector<ultra::Complex> X(len), t(len);
        std::vector<float> x(len);
        constexpr int kPasses = 400;
        int over_probe = 0, over_threshold = 0;
        const float threshold = w.groupStartMarkerNoiseThreshold(budget);
        for (int pass = 0; pass < kPasses; ++pass) {
            // White Gaussian noise drawn in the band only (Hermitian spectrum, real signal).
            std::fill(X.begin(), X.end(), ultra::Complex(0.0f, 0.0f));
            for (size_t k = 1; k < len / 2; ++k) {
                const double f = static_cast<double>(k) * fs / static_cast<double>(len);
                if (f < lo || f > hi) continue;
                X[k] = ultra::Complex(gauss(rng), gauss(rng));
                X[len - k] = std::conj(X[k]);
            }
            fft.inverse(X, t);
            for (size_t i = 0; i < len; ++i) x[i] = t[i].real();
            ultra::SyncResult r;
            w.detectDataSync(ultra::SampleSpan(x.data(), x.size()), r, 0.0f, 0.15f);
            over_probe += r.correlation >= probe;
            over_threshold += r.correlation >= threshold;
        }
        const double model = ltsPairNoiseExceedance(probe, n_sym, 8.0);
        const double measured = static_cast<double>(over_probe) / kPasses;
        std::cout << name << " noise: P(score >= " << probe << ") " << measured << " (law "
                  << model << "), group-start threshold " << threshold << ", reached "
                  << over_threshold << "/" << kPasses << "\n";
        CHECK(measured > model / 3.0 && measured < model * 3.0,
              std::string(name) + ": noise P(score >= " + std::to_string(probe) + ") measured " +
                  std::to_string(measured) + " vs the law's " + std::to_string(model));
        CHECK(over_threshold == 0,
              std::string(name) + ": no noise pass reaches the group-start threshold");
    }
}

int main() {
    test_lts_pair_noise_law();
    test_mean_abs_llr();
    test_future_training_start_is_deferred_not_clamped();
    test_presync_llr_quality();
    test_invalid_ofdm_lts_training();
    test_light_sync_thresholds();
    test_light_sync_thresholds_same_for_every_rung();
    test_light_sync_decision();
    test_cfo_drift_limit();
    test_connected_anchor_cfo_seed();
    test_pilot_cfo_update();
    test_burst_outcome_cfo_reconciliation();
    test_weak_chirp_does_not_establish();
    test_cfo_step();

    if (tests_failed != 0) {
        std::cout << "StreamingSignalPolicy: " << (tests_run - tests_failed)
                  << "/" << tests_run << " passed\n";
        return 1;
    }

    std::cout << "StreamingSignalPolicy: " << tests_run << "/" << tests_run << " passed\n";
    return 0;
}
