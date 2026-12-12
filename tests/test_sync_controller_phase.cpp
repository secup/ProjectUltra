// test_sync_controller_phase — Phase-D equivalence guard.
//
// Validates DETERMINISTICALLY that the legacy 4-state WarmSyncPhase machine
// {COLD,WARM,DEGRADED,RECOVERY} is a PURE FUNCTION of (warm_sync_active_,
// consecutive_sync_misses_), i.e. the stored warm_sync_phase_ always equals
// derivePhase(). This is the safety proof for the §7 collapse to the 3-state
// SyncMode: the GUI fading runs (Good@12) never reach DEGRADED/RECOVERY, so the
// risky branches can only be exercised here. Drives the controller through every
// state + transition boundary (the 2/4 miss thresholds) and asserts equivalence
// after each step. Stays as a permanent regression guard on the derivation.

#include "sync/sync_controller.hpp"
#include "sync/cfo_acquisition.hpp"
#include "ultra/band_plan.hpp"
#include "ultra/types.hpp"

#include <iostream>
#include "env_compat.hpp"

using namespace ultra;
using sync::SyncController;
using Phase = sync::frame_arrival_policy::WarmSyncPhase;

namespace {

int tests_run = 0;
int tests_failed = 0;

const char* name(Phase p) { return sync::frame_arrival_policy::warmSyncPhaseName(p); }

#define CHECK(cond, msg)                                       \
    do {                                                       \
        ++tests_run;                                           \
        if (!(cond)) {                                         \
            ++tests_failed;                                    \
            std::cout << "FAIL: " << msg << "\n";              \
        }                                                      \
    } while (0)

// §7 collapse: the stored 4-state field is gone; the phase is DERIVED from
// (warm_sync_active_, consecutive_sync_misses_). This guards the derived machine —
// derivePhase() must return the expected state for the known miss sequence, incl.
// the exact 2/4 boundaries.
void expectPhase(SyncController& sc, Phase expected, const char* where) {
    CHECK(sc.derivePhase() == expected,
          std::string("wrong phase @") + where + ": got=" + name(sc.derivePhase()) +
              " expected=" + name(expected));
}

void test_phase_march() {
    SyncController sc;
    sc.reset();
    sc.resetFrameArrivalTracking();
    expectPhase(sc, Phase::COLD, "after-reset");

    // Seed a warm cadence (active=true, misses=0) → WARM.
    sc.seedArrivalAfterDelay(/*total_fed_abs=*/48000, /*delay_samples=*/4800, /*confidence=*/0.8f);
    expectPhase(sc, Phase::WARM, "after-seed");

    // March consecutive sync misses across the 2/4 thresholds.
    sc.noteFrameArrivalSyncMiss();  // misses=1
    expectPhase(sc, Phase::WARM, "miss=1");
    sc.noteFrameArrivalSyncMiss();  // misses=2  -> DEGRADED (kWarmSyncMissesBeforeDegraded)
    expectPhase(sc, Phase::DEGRADED, "miss=2");
    sc.noteFrameArrivalSyncMiss();  // misses=3
    expectPhase(sc, Phase::DEGRADED, "miss=3");
    sc.noteFrameArrivalSyncMiss();  // misses=4  -> RECOVERY (active cleared)
    expectPhase(sc, Phase::RECOVERY, "miss=4");
    sc.noteFrameArrivalSyncMiss();  // misses=5  -> RECOVERY (active already false)
    expectPhase(sc, Phase::RECOVERY, "miss=5");
}

void test_recovery_back_to_warm() {
    SyncController sc;
    sc.reset();
    sc.resetFrameArrivalTracking();
    sc.seedArrivalAfterDelay(48000, 4800, 0.8f);
    for (int i = 0; i < 4; ++i) sc.noteFrameArrivalSyncMiss();  // -> RECOVERY
    expectPhase(sc, Phase::RECOVERY, "pre-recover");

    // A successful frame must snap straight back to WARM (misses reset to 0). The
    // success path early-returns unless there is a prediction or an anchor; arm the anchor.
    sc.expect_full_ofdm_anchor_ = true;
    sc.noteFrameArrivalSuccess(/*frame_start_abs=*/96000, /*frame_end_abs=*/100000);
    expectPhase(sc, Phase::WARM, "after-success-recover");
}

void test_reset_returns_cold() {
    SyncController sc;
    sc.reset();
    sc.resetFrameArrivalTracking();
    sc.seedArrivalAfterDelay(48000, 4800, 0.8f);
    sc.noteFrameArrivalSyncMiss();
    sc.noteFrameArrivalSyncMiss();
    expectPhase(sc, Phase::DEGRADED, "pre-reset");
    sc.resetFrameArrivalTracking();
    expectPhase(sc, Phase::COLD, "after-reset2");
}

void test_clean_group_arms_the_group_start_search() {
    SyncController sc;
    sc.reset();
    sc.resetFrameArrivalTracking();
    sc.seedArrivalAfterDelay(48000, 4800, 0.8f);
    sc.noteFrameArrivalSyncMiss();

    sc.noteGroupDelivered(/*group_seq=*/7, /*retransmission_required=*/false);

    expectPhase(sc, Phase::WARM, "clean-group-light-anchor");
    CHECK(sc.consecutiveSyncMisses() == 0,
          "clean delivered group must refresh the warm miss counter");
    CHECK(sc.frameArrivalConfidence() >= 0.5f,
          "clean delivered group must preserve warm confidence");
    CHECK(sc.expect_full_ofdm_anchor_,
          "a delivered group must arm the next group-start search");
}

void test_failed_group_forces_full_anchor_without_cooling_sync() {
    SyncController sc;
    sc.reset();
    sc.resetFrameArrivalTracking();
    sc.seedArrivalAfterDelay(48000, 4800, 0.8f);
    sc.noteFrameArrivalSyncMiss();

    sc.noteGroupDelivered(/*group_seq=*/8, /*retransmission_required=*/true);

    expectPhase(sc, Phase::WARM, "failed-group-full-anchor");
    CHECK(sc.consecutiveSyncMisses() == 0,
          "acquired failed group must still refresh the warm miss counter");
    CHECK(sc.frameArrivalConfidence() >= 0.5f,
          "acquired failed group must preserve warm confidence");
    CHECK(sc.expect_full_ofdm_anchor_,
          "group requiring retransmission must override stale NEXT_LIGHT and search full");
}

// BUG-POSITION-GATE-RING-VS-ABS: the WARM position gate (process the predicted frame when its
// light LTS reads at the noise floor) works on the ABSOLUTE sample clock, so it fires the same in a
// session's 500th second as in its first. Its caller passed the 50 s ring buffer's position until
// 2026-12-02, which equals the absolute position only before the ring first wraps: past 50 s the
// gate never fired, and a burst whose descriptor decoded but whose data LTS sat in a fade was lost
// outright (the sender then waited out its whole retransmission timeout).
void test_position_gate_absolute_past_the_ring() {
    SyncController sc;
    sc.reset();
    sc.resetFrameArrivalTracking();
    const size_t now_abs = 10u * 2400000u;  // 500 s into a session, ten ring lengths
    sc.seedArrivalAfterDelay(now_abs, /*delay_samples=*/4800, /*confidence=*/0.8f);
    expectPhase(sc, Phase::WARM, "position-gate seed");
    sync::signal_policy::LightSyncThresholds th;
    th.narrow_expected_window = true;
    const size_t expected_abs = now_abs + 4800;
    const auto gated = sc.acceptLightSyncCandidate(
        /*detector_found=*/false, /*correlation=*/0.10f, /*connected=*/true,
        /*known_cfo=*/0.0f, /*search_start_abs=*/expected_abs - 1000, /*window=*/4416, th);
    CHECK(gated.found && gated.position_gated && gated.position_gate_abs == expected_abs,
          "WARM narrow window past the ring: the predicted frame is processed (position gate)");
    const auto elsewhere = sc.acceptLightSyncCandidate(
        false, 0.10f, true, 0.0f, /*search_start_abs=*/expected_abs + 100, 4416, th);
    CHECK(!elsewhere.position_gated, "a window that does not hold the predicted frame: no gate");
}

// BUG-LIGHT-SYNC-THRESHOLD-BY-MODULATION: in the warm window, the decision is the rule's, the same
// for every rung (the rule has no rung input). A score at or above the WARM floor places the frame
// at the detector's peak; a score under it - including the 0.25-0.50 band where 8PSK-64QAM used to
// lock on the peak (their floor was 0.25) - is rejected and the WARM position gate processes the
// predicted frame instead. No weak accept, whatever the reject streak.
void test_warm_window_subfloor_score_takes_the_predicted_position() {
    namespace sp = sync::signal_policy;
    const auto th = sp::lightSyncThresholds(/*is_narrowband=*/false, /*connected=*/true,
                                            /*streak=*/0, /*narrow_expected_window=*/true,
                                            /*wide=*/9600, /*narrow=*/2176);
    for (const float corr : {0.30f, 0.40f, 0.47f}) {
        SyncController sc;
        sc.reset();
        sc.resetFrameArrivalTracking();
        const size_t now_abs = 480000;
        sc.seedArrivalAfterDelay(now_abs, /*delay_samples=*/4800, /*confidence=*/0.8f);
        const size_t expected_abs = now_abs + 4800;
        const auto a = sc.acceptLightSyncCandidate(
            /*detector_found=*/true, corr, /*connected=*/true, /*known_cfo=*/0.0f,
            /*search_start_abs=*/expected_abs - 960, /*window=*/4416, th);
        CHECK(a.found && a.position_gated && a.position_gate_abs == expected_abs,
              "warm window: a sub-floor score is processed at the predicted position");
    }
    SyncController sc;
    sc.reset();
    sc.resetFrameArrivalTracking();
    sc.seedArrivalAfterDelay(480000, 4800, 0.8f);
    const auto peak = sc.acceptLightSyncCandidate(true, sp::kWarmWindowFloor, true, 0.0f,
                                                  480000 + 4800 - 960, 4416, th);
    CHECK(peak.found && !peak.position_gated,
          "warm window: a score at the WARM floor keeps the detector's peak");
}

}  // namespace

// BUG-LOADSHED-SKIPS-DESCRIPTOR-GROUP: a descriptor decoded late leaves the cursor at its group's
// start, seconds behind live. The real-time LOAD-SHED (search fell behind) must hold until the
// cursor has passed the declared group's anchor span; without the protection it sheds as before.
void test_load_shed_holds_at_a_late_descriptors_group() {
    for (const bool protect : {false, true}) {
        SyncController sc;
        sc.reset();
        sc.resetFrameArrivalTracking();
        sc.real_time_audio_ = true;
        constexpr size_t kFs = 48000;
        const std::vector<float> audio(10 * kFs, 0.1f);
        const size_t group_start_abs = 4 * kFs;
        {
            std::lock_guard<std::mutex> lock(sc.ring_.buffer_mutex_);
            sc.ring_.writeSamplesToRingLocked(audio.data(), audio.size());
            sc.ring_.total_fed_ = audio.size();
            sc.ring_.correlation_pos_ = sc.ring_.absoluteToRingLocked(group_start_abs);
            if (protect) sc.protectFromLoadShedUntilLocked(group_start_abs + 60000);
        }
        // A full-anchor (chirp) search: 2.5 s window, 0.1 s step.
        const auto win = sc.acquireSearchWindow(/*use_light_search=*/false,
                                                /*connected_data_preamble=*/true,
                                                /*disconnected_mc_dpsk=*/false,
                                                /*min_search=*/120000, /*data_symbol_samples=*/2240,
                                                /*correlation_step=*/4800,
                                                SyncController::kWidebandChirpCfoPeakLeadSamples);
        CHECK(win.ready, "the search window is ready");
        if (protect) {
            // The chirp search reads a short lead before its cursor (its chirp's CFO peak lead, INV-CHIRP-003).
            CHECK(win.search_start_abs <= group_start_abs &&
                      win.search_start_abs + kFs / 2 >= group_start_abs,
                  "protected: the search starts at the late descriptor's group (got " +
                      std::to_string(win.search_start_abs) + ")");
        } else {
            CHECK(win.search_start_abs > group_start_abs + 2 * kFs,
                  "unprotected: the load-shed skips ahead toward live (got " +
                      std::to_string(win.search_start_abs) + ")");
        }
    }
}

// INV-CHIRP-003 (ARCHITECTURE_PLAN B3): a connected chirp search starts its chirp's CFO peak
// lead before the search floor - kappa x the acquisition range. The 500 Hz OFDM chirp (kappa 48)
// needs 2400 samples at its +50 Hz edge; the wideband constant (1000) lost its up peak above +21 Hz.
void test_chirp_search_lead_follows_the_chirp() {
    using ultra::sync::chirpCfoPeakLeadSamples;
    namespace bp = ultra::band_plan;
    const size_t wide = chirpCfoPeakLeadSamples(bp::kWideChirp.low_hz, bp::kWideChirp.high_hz,
                                                bp::kWideChirpDurationMs, 48000.0);
    const size_t narrow_ofdm = chirpCfoPeakLeadSamples(bp::kNarrowChirp.low_hz,
                                                       bp::kNarrowChirp.high_hz, 500.0f, 48000.0);
    const size_t narrow_mc = chirpCfoPeakLeadSamples(bp::kNarrowChirp.low_hz,
                                                     bp::kNarrowChirp.high_hz, 1000.0f, 48000.0);
    CHECK(wide == 1000 && wide == SyncController::kWidebandChirpCfoPeakLeadSamples,
          "wideband chirp lead: kappa 10 x 100 Hz = 1000 (got " + std::to_string(wide) + ")");
    CHECK(narrow_ofdm == 2400,
          "500 Hz OFDM chirp lead: kappa 48 x 50 Hz = 2400 (got " + std::to_string(narrow_ofdm) + ")");
    CHECK(narrow_mc == 4800,
          "500 Hz MC-DPSK chirp lead: kappa 96 x 50 Hz = 4800 (got " + std::to_string(narrow_mc) + ")");
    CHECK(ultra::presets::narrowbandOFDM().chirp_duration_ms == 500.0f &&
              ultra::presets::narrowbandOFDM().chirp_f_start == bp::kNarrowChirp.low_hz &&
              ultra::presets::narrowbandOFDM().chirp_f_end == bp::kNarrowChirp.high_hz,
          "the 500 Hz OFDM geometry's chirp is the one sized above");

    // The search window: a connected chirp search right at the floor reads the lead it is given.
    constexpr size_t kFs = 48000;
    for (const size_t lead : {wide, narrow_ofdm}) {
        SyncController sc;
        sc.reset();
        sc.resetFrameArrivalTracking();
        const std::vector<float> audio(6 * kFs, 0.1f);
        const size_t floor_abs = 3 * kFs;
        {
            std::lock_guard<std::mutex> lock(sc.ring_.buffer_mutex_);
            sc.ring_.writeSamplesToRingLocked(audio.data(), audio.size());
            sc.ring_.total_fed_ = audio.size();
            sc.ring_.correlation_pos_ = sc.ring_.absoluteToRingLocked(floor_abs);
            sc.ring_.setSearchFloorLocked(floor_abs);
        }
        const auto win = sc.acquireSearchWindow(/*use_light_search=*/false,
                                                /*connected_data_preamble=*/true,
                                                /*disconnected_mc_dpsk=*/false,
                                                /*min_search=*/120000, /*data_symbol_samples=*/2240,
                                                /*correlation_step=*/4800, lead);
        CHECK(win.ready && win.search_start_abs + lead == floor_abs &&
                  win.pre_floor_lead_samples == lead,
              "a chirp search at the floor starts " + std::to_string(lead) +
                  " samples before it (start " + std::to_string(win.search_start_abs) +
                  ", lead " + std::to_string(win.pre_floor_lead_samples) + ")");
    }
}

// BUG-WARM-HANDOFF-LIGHT-SEARCH-GRINDS: a connected light-LTS pass runs only on the warm cadence
// window that is due at the cursor (the frame contiguous with the last decoded one, no miss since).
// Every other light pass arms the group-start search and returns no window - the light LTS never
// scans audio at an unknown position (it did, 12 rejected windows at a time, past the next turn's
// descriptor). An already armed controller still serves a light request (no pass that never runs).
void test_light_search_only_on_a_due_cadence_window() {
    constexpr size_t kFs = 48000;
    constexpr size_t kSymbol = 1120;  // wideband 1024 + CP
    constexpr size_t kStep = 4800;
    const std::vector<float> audio(10 * kFs, 0.1f);
    const size_t frame_start = 3 * kFs;
    const size_t frame_end = 4 * kFs;  // the next contiguous frame is predicted here
    // A controller that just decoded [frame_start, frame_end) and kept its warm state (the
    // descriptor hand-off), its cursor and floor at the frame's end.
    auto decoded = [&](SyncController& sc) {
        sc.reset();
        sc.resetFrameArrivalTracking();
        std::lock_guard<std::mutex> lock(sc.ring_.buffer_mutex_);
        sc.ring_.writeSamplesToRingLocked(audio.data(), audio.size());
        sc.ring_.total_fed_ = audio.size();
        sc.expect_full_ofdm_anchor_ = true;  // the anchor that found the frame
        sc.noteFrameArrivalSuccess(frame_start, frame_end);
        sc.expect_full_ofdm_anchor_ = false;  // warm hand-off: a contiguous frame follows
        sc.ring_.correlation_pos_ = sc.ring_.absoluteToRingLocked(frame_end);
        sc.ring_.setSearchFloorLocked(frame_end);
    };
    auto lightPass = [&](SyncController& sc) {
        return sc.acquireSearchWindow(/*use_light_search=*/true, /*connected_data_preamble=*/true,
                                      /*disconnected_mc_dpsk=*/false, /*min_search=*/9600,
                                      kSymbol, kStep, SyncController::kWidebandChirpCfoPeakLeadSamples);
    };
    {
        SyncController sc;
        decoded(sc);
        const auto win = lightPass(sc);
        CHECK(win.ready && win.used_warm_timed_window && win.used_warm_narrow_window,
              "due cadence window: a narrow warm light-LTS window at the predicted frame");
        CHECK(win.search_start_abs <= frame_end &&
                  frame_end < win.search_start_abs + win.search_buffer.size(),
              "the narrow window holds the predicted frame start");
        CHECK(!sc.expect_full_ofdm_anchor_, "due cadence window: the group-start search stays off");
    }
    {
        SyncController sc;
        decoded(sc);
        sc.noteFrameArrivalSyncMiss();  // the predicted frame was not there (turn end, fade)
        const auto win = lightPass(sc);
        CHECK(!win.ready, "missed prediction: no light window");
        CHECK(sc.expect_full_ofdm_anchor_, "missed prediction: the group-start search is armed");
        const auto next = sc.acquireSearchWindow(false, true, false, 21800, 0, kStep,
                                                 SyncController::kWidebandChirpCfoPeakLeadSamples);
        CHECK(next.ready && !next.used_warm_timed_window,
              "the next pass gets a group-start window at the cursor");
    }
    {
        SyncController sc;
        decoded(sc);
        {
            std::lock_guard<std::mutex> lock(sc.ring_.buffer_mutex_);
            sc.ring_.correlation_pos_ = sc.ring_.absoluteToRingLocked(frame_end + kFs);
        }
        const auto win = lightPass(sc);
        CHECK(!win.ready && sc.expect_full_ofdm_anchor_,
              "prediction behind the cursor: the group-start search is armed");
    }
    {
        SyncController sc;
        decoded(sc);
        sc.seedArrivalAfterDelay(/*total_fed_abs=*/frame_end, /*delay_samples=*/2 * kFs, 0.8f);
        const auto win = lightPass(sc);
        CHECK(!win.ready && sc.expect_full_ofdm_anchor_,
              "prediction ahead of the cursor (a guessed reply time): the group-start search");
    }
    {
        SyncController sc;
        decoded(sc);
        sc.resetFrameArrivalTracking();  // no prediction at all
        const auto win = lightPass(sc);
        CHECK(!win.ready && sc.expect_full_ofdm_anchor_,
              "no prediction: the group-start search is armed");
        const auto again = lightPass(sc);
        CHECK(again.ready, "already armed: a light request is still served, never a dead pass");
    }
}

// BUG-SYNC-CURSOR-ORIGIN-JUMP: a cursor that steps onto ring position 0 of a full ring searches the
// audio from there. It took 0 for "never searched" and jumped to the write head: the unsearched
// backlog (here 2.6 s, the chirp of a TURNOVER in TNC sweep 5) was never searched.
void test_cursor_at_the_ring_origin_searches_its_backlog() {
    SyncController sc;
    sc.reset();
    sc.resetFrameArrivalTracking();
    const size_t capacity = sc.ring_.buffer_capacity_samples_;
    constexpr size_t kBacklog = 124800;  // past the 2.5 s chirp window
    const std::vector<float> audio(capacity + kBacklog, 0.1f);
    {
        std::lock_guard<std::mutex> lock(sc.ring_.buffer_mutex_);
        sc.ring_.writeSamplesToRingLocked(audio.data(), audio.size());
        sc.ring_.total_fed_ = audio.size();
        sc.ring_.correlation_pos_ = 0;  // a 100 ms step wrapped onto the origin
        CHECK(sc.ring_.ringPosToAbsoluteLocked(0) == capacity, "ring position 0 is the second lap");
    }
    const auto win = sc.acquireSearchWindow(/*use_light_search=*/false,
                                            /*connected_data_preamble=*/false,
                                            /*disconnected_mc_dpsk=*/true,
                                            /*min_search=*/120000, /*data_symbol_samples=*/0,
                                            /*correlation_step=*/4800,
                                                SyncController::kWidebandChirpCfoPeakLeadSamples);
    CHECK(win.ready, "a cursor at the ring origin with 2.6 s unsearched gets a search window");
    CHECK(win.search_start_abs <= capacity &&
              win.search_start_abs + SyncController::kSearchBacktrackSamples >= capacity,
          "the window starts at the cursor (less the backtrack), not at live (got " +
              std::to_string(win.search_start_abs) + ")");
}

int main() {
    test_cursor_at_the_ring_origin_searches_its_backlog();
    test_phase_march();
    test_recovery_back_to_warm();
    test_reset_returns_cold();
    test_clean_group_arms_the_group_start_search();
    test_failed_group_forces_full_anchor_without_cooling_sync();
    test_position_gate_absolute_past_the_ring();
    test_load_shed_holds_at_a_late_descriptors_group();
    test_chirp_search_lead_follows_the_chirp();
    test_light_search_only_on_a_due_cadence_window();
    test_warm_window_subfloor_score_takes_the_predicted_position();

    std::cout << (tests_failed == 0 ? "PASS" : "FAIL") << ": " << (tests_run - tests_failed)
              << "/" << tests_run << " sync-controller phase checks\n";
    return tests_failed == 0 ? 0 : 1;
}
