#include <algorithm>
#include <cstddef>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_correlator.hpp"
#include "sync/sweep_leakage.hpp"

// SweepLeakage reads time before the stream's first sample as silence: a check near the start
// answers as it would after any length of real silence, whatever the stream holds later.

namespace ultra::sync {

namespace {

constexpr SampleTime kSpread = 240;  // the detector's 5 ms
constexpr double kStrength = 18.0;   // a sweep over the 500 Hz threshold (14.5)

struct Patch {
    SampleTime from;
    SampleTime to;
};

// The 500 Hz check of a weaker sweep 200 samples after a stronger one, both starting before the
// stream so that their frequencies cross at its first sample, on a stream `lead` samples of
// silence longer, with band energy 1 on `patches`.
bool explainsAfter(SampleTime lead, const std::vector<Patch>& patches) {
    const ChirpCorrelator correlator(kNarrowChirp);
    SweepLeakage leakage(kNarrowChirp, correlator, kSpread);
    const SampleTime source = -sweepSamples(kNarrowChirp) / 2 - 100;
    const SampleTime weaker = source + 200;
    // Due when the weaker sweep's cluster closes and its window's band energy is in.
    const SampleTime due = weaker + correlator.bandLead() + kSpread + 1;
    for (SampleTime n = 0; n <= lead + due; ++n) {
        const SampleTime at = n - lead;
        const bool loud = std::ranges::any_of(
            patches, [at](const Patch& p) { return at >= p.from && at < p.to; });
        leakage.add(n, loud ? 1.0 : 0.0);
    }
    return leakage.explains(source + lead, weaker + lead, kStrength);
}

}  // namespace

// The source's content inside the weaker window, and band energy past everything the check reads:
// silent where the frequencies cross, nothing is explained, with or without real silence first.
ULTRA_TEST(aLeakageCheckAtTheStreamsStartReadsSilenceBeforeIt) {
    const SampleTime lead = sweepSamples(kNarrowChirp);
    const Patch content{.from = 3000, .to = 4200};
    for (const SampleTime later : {53000, 54000, 55000}) {
        const std::vector<Patch> patches{content, {.from = later, .to = later + 240}};
        CHECK(!explainsAfter(lead, patches));
        CHECK(explainsAfter(0, patches) == explainsAfter(lead, patches));
    }
    // Content where they cross: explained, with or without silence first.
    const std::vector<Patch> crossing{content, {.from = 0, .to = 240}};
    CHECK(explainsAfter(0, crossing));
    CHECK(explainsAfter(lead, crossing));
}

namespace {

// How many sources from `earliest` to the end of the reach explain a weaker sweep whose window is
// loud in blocks `first` and `second` alone; the check for a source not known yet must refuse each.
std::size_t explainedLater(const ChirpCorrelator& correlator, int first, int second) {
    constexpr SampleTime kBlock = 1548;  // 48,000 samples in 31 blocks
    const SampleTime weaker = 2 * sweepSamples(kNarrowChirp);
    const SampleTime earliest = weaker + 43'651;  // the 500 Hz short call's
    SweepLeakage leakage(kNarrowChirp, correlator, kSpread);
    for (SampleTime n = 0; n < weaker + 2 * sweepSamples(kNarrowChirp) + 15'000; ++n) {
        const SampleTime at = (n - weaker) / kBlock;
        leakage.add(n, n >= weaker && (at == first || at == second) ? 1.0 : 1e-6);
    }
    std::size_t explained = 0;
    for (SampleTime source = earliest; source < weaker + leakage.reach(); source += 700) {
        if (!leakage.explains(source, weaker, kStrength)) continue;
        ++explained;
        CHECK(leakage.mayBeOfLater(earliest, weaker, kStrength));
    }
    return explained;
}

}  // namespace

// A second patch of energy beside the source's own, which its footprint leaves out, does not make
// the early check the milder one: every two blocks of the part such a source can reach.
ULTRA_TEST(aLaterSourceIsNeverUnderrated) {
    const ChirpCorrelator correlator(kNarrowChirp);
    std::size_t explained = 0;
    for (int first = 22; first <= 30; ++first)
        for (int second = first; second <= 30; ++second)
            explained += explainedLater(correlator, first, second);
    CHECK(explained > 0);
}

}  // namespace ultra::sync
