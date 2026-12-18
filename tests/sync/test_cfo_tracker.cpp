#include <cmath>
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

// Accepted frames certify their sigma-weighted mean, bounded at three sigma of it.
ULTRA_TEST(acceptedFramesCertifyTheirWeightedMean) {
    CfoTracker tracker;
    tracker.chirp(7.0, 4.8, 0);
    const std::vector<CfoReading> reads{{.read_hz = 7.2, .sigma_hz = 0.2},
                                        {.read_hz = 7.6, .sigma_hz = 0.4}};
    tracker.accepted(reads, 96000);
    const auto now = tracker.prior(96000);
    CHECK(now.has_value());
    if (!now) return;
    CHECK(now->certified);
    // Weights 25 and 6.25: (25 * 7.2 + 6.25 * 7.6) / 31.25 = 7.28; 3 / sqrt(31.25) = 0.537.
    CHECK_NEAR(now->hz, 7.28, 1e-9);
    CHECK_NEAR(now->bound_hz, 3.0 / std::sqrt(31.25), 1e-9);
}

// Frames without an LTS sigma add nothing, and with none the tracker holds what it had.
ULTRA_TEST(readingsWithoutSigmaHold) {
    CfoTracker tracker;
    tracker.chirp(-3.0, 4.8, 0);
    const std::vector<CfoReading> reads{{.read_hz = 9.0, .sigma_hz = std::nan("")},
                                        {.read_hz = 9.0, .sigma_hz = 0.0}};
    tracker.accepted(reads, 1000);
    const auto now = tracker.prior(0);
    CHECK(now.has_value());
    if (now) CHECK(now->hz == -3.0 && !now->certified);
}

// A later chirp is the sender's evidence of where it stands now: it replaces a certified value.
ULTRA_TEST(aLaterChirpReplacesACertifiedValue) {
    CfoTracker tracker;
    tracker.chirp(7.0, 4.8, 0);
    const std::vector<CfoReading> reads{{.read_hz = 7.1, .sigma_hz = 0.1}};
    tracker.accepted(reads, 1000);
    tracker.chirp(19.0, 4.8, 2000);
    const auto now = tracker.prior(2000);
    CHECK(now.has_value());
    if (now) CHECK(now->hz == 19.0 && !now->certified);
}

}  // namespace ultra::sync
