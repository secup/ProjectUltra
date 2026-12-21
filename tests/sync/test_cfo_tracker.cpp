#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "sync/cfo_tracker.hpp"

namespace ultra::sync {

// Nothing is known before the peer's first chirp: no prior, never 0 Hz by default.
ULTRA_TEST(noPriorBeforeAChirp) {
    const CfoTracker tracker;
    CHECK(!tracker.prior(0).has_value());
}

// A chirp is an uncertified prior at its reading, its phantom bound growing with the drift
// allowance. A peer at exactly 0 Hz is measured: the prior exists (SPEC, CFO state).
ULTRA_TEST(aChirpIsAnUncertifiedPrior) {
    CfoTracker tracker;
    tracker.chirp(0.0, 4.8, 48000);
    const auto now = tracker.prior(48000);
    CHECK(now.has_value());
    if (!now) return;
    CHECK(now->hz == 0.0 && !now->certified);
    CHECK_NEAR(now->bound_hz, 4.8, 1e-12);
    const auto later = tracker.prior(48000 + 20 * 48000);
    CHECK(later.has_value());
    if (later) CHECK_NEAR(later->bound_hz, 4.8 + 20.0 * kDialDriftHzPerS, 1e-9);
}

// Frames read at one grid certify that grid, never their measured mean (that would walk on noise),
// bounded by its distance from the mean plus three of the mean's sigmas.
ULTRA_TEST(acceptedFramesCertifyTheirGrid) {
    CfoTracker tracker;
    tracker.chirp(7.0, 4.8, 0);
    const std::vector<CfoReading> reads{{.read_hz = 7.3, .measured_hz = 7.2, .sigma_hz = 0.2},
                                        {.read_hz = 7.3, .measured_hz = 7.6, .sigma_hz = 0.4}};
    tracker.accepted(reads, 96000);
    const auto now = tracker.prior(96000);
    CHECK(now.has_value());
    if (!now) return;
    CHECK(now->certified);
    // Weights 25 and 6.25: measured (25 * 7.2 + 6.25 * 7.6) / 31.25 = 7.28; 3 / sqrt(31.25).
    CHECK(now->hz == 7.3);
    CHECK_NEAR(now->bound_hz, 0.02 + 3.0 / std::sqrt(31.25), 1e-9);
}

// Every frame read at a grid 3 Hz from what it measured: a common offset, not noise. One frame or
// fourteen, the bound keeps it (Codex on #360: as independent reads, 14 certified 2.41 Hz), and
// the drift allowance adds to it.
ULTRA_TEST(aCommonOffsetStaysInTheBound) {
    for (const std::size_t frames : {1U, 3U, 14U}) {
        CfoTracker tracker;
        tracker.chirp(4.3, 4.8, 0);
        const std::vector<CfoReading> reads(frames,
                                            {.read_hz = 4.3, .measured_hz = 7.3, .sigma_hz = 0.05});
        tracker.accepted(reads, 0);
        const double noise = 3.0 * 0.05 / std::sqrt(static_cast<double>(frames));
        const auto now = tracker.prior(0);
        const auto later = tracker.prior(SampleTime{20} * 48000);
        CHECK(now.has_value() && later.has_value());
        if (!now || !later) continue;
        CHECK(now->hz == 4.3);
        CHECK_NEAR(now->bound_hz, 3.0 + noise, 1e-9);
        CHECK_NEAR(later->bound_hz, 3.0 + noise + 20.0 * kDialDriftHzPerS, 1e-9);
    }
}

// Frames that passed at two grids (a descriptor at the prior, 4 Hz off; members only at the LTS's
// value): the grid nearest what they measured, never a mean between grids no frame was read at.
ULTRA_TEST(theGridNearestTheMeasurementIsCertified) {
    CfoTracker tracker;
    tracker.chirp(3.3, 4.8, 0);
    const std::vector<CfoReading> reads{{.read_hz = 3.3, .measured_hz = 7.37, .sigma_hz = 0.01},
                                        {.read_hz = 7.34, .measured_hz = 7.34, .sigma_hz = 0.01},
                                        {.read_hz = 7.31, .measured_hz = 7.31, .sigma_hz = 0.01}};
    tracker.accepted(reads, 0);
    const auto now = tracker.prior(0);
    CHECK(now.has_value());
    if (!now) return;
    CHECK(now->hz == 7.34);
    CHECK_NEAR(now->bound_hz, 0.0 + 3.0 * 0.01 / std::sqrt(3.0), 1e-9);
}

// Frames without an LTS sigma add nothing, and with none the tracker holds what it had.
ULTRA_TEST(readingsWithoutSigmaHold) {
    CfoTracker tracker;
    tracker.chirp(-3.0, 4.8, 0);
    const std::vector<CfoReading> reads{
        {.read_hz = 9.0, .measured_hz = 9.0, .sigma_hz = std::nan("")},
        {.read_hz = 9.0, .measured_hz = 9.0, .sigma_hz = 0.0},
        {.read_hz = 9.0, .measured_hz = std::nan(""), .sigma_hz = 0.1}};
    tracker.accepted(reads, 1000);
    const auto now = tracker.prior(0);
    CHECK(now.has_value());
    if (now) CHECK(now->hz == -3.0 && !now->certified);
}

// A later chirp is the sender's evidence of where it stands now: it replaces a certified value.
ULTRA_TEST(aLaterChirpReplacesACertifiedValue) {
    CfoTracker tracker;
    tracker.chirp(7.0, 4.8, 0);
    const std::vector<CfoReading> reads{{.read_hz = 7.1, .measured_hz = 7.1, .sigma_hz = 0.1}};
    tracker.accepted(reads, 1000);
    tracker.chirp(19.0, 4.8, 2000);
    const auto now = tracker.prior(2000);
    CHECK(now.has_value());
    if (now) CHECK(now->hz == 19.0 && !now->certified);
}

// A frame read off its prior's centre: the prior's bound is about the centre, so about the read's
// grid it is wider by the move, and never leaves out a sender both bounds hold (prior 0 +- 1, a
// read moved to 1.5 measuring +- 2.25: a sender at -0.5 is 2.0 away). The tighter bound stands.
ULTRA_TEST(aBoundIsCarriedToTheGridAFrameWasReadAt) {
    constexpr double kNone = std::numeric_limits<double>::infinity();
    CHECK(boundAtGrid(1.5, 2.25, 0.0, 1.0) == 2.25);
    CHECK(boundAtGrid(-1.5, 2.25, 0.0, 1.0) == 2.25);
    CHECK(boundAtGrid(1.5, kNone, 0.0, 1.0) == 2.5);
    CHECK(boundAtGrid(7.0, 2.25, 7.0, 1.0) == 1.0);
    CHECK(boundAtGrid(7.0, kNone, 7.0, 1.0) == 1.0);
    CHECK(boundAtGrid(1.5, 0.25, 0.0, 1.0) == 0.25);
}

}  // namespace ultra::sync
