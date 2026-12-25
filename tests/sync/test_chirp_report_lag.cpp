#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "chirp_air.hpp"
#include "sim/noise.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_correlator.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::sync {

using test::Air;
using test::detect;
using test::kLead;
using test::kOrders;
using test::received;
using test::Slot;
using test::slotsReceived;
using test::startOf;

namespace {

// The detector fed a sample at a time and never finished; every chirp must come out within
// reportLag() of its start.
std::vector<ChirpDetection> detectOnTime(const ChirpGeometry& geometry,
                                         const std::vector<float>& audio,
                                         std::optional<SampleTime> max_report_lag) {
    ChirpDetector detector(geometry, 1.0, max_report_lag);
    std::vector<ChirpDetection> found;
    for (std::size_t at = 0; at < audio.size(); ++at) {
        const std::size_t before = found.size();
        detector.push(std::span(audio).subspan(at, 1), found);
        for (std::size_t n = before; n < found.size(); ++n)
            CHECK(static_cast<SampleTime>(at) <= found[n].start + detector.reportLag());
    }
    return found;
}

// Sweeps one spacing apart at `levels`, alternating from `order`'s first sweep, and the slots
// the pairs found start at.
struct Chain {
    std::vector<double> levels;
    std::vector<std::size_t> pairs;
};

// The chain received at 20 dB and fed a sample at a time: its pairs, in `order`, at their starts.
void checkChain(const Chain& chain, ChirpOrder order,
                std::optional<SampleTime> max_report_lag = std::nullopt) {
    std::vector<Slot> slots;
    slots.reserve(chain.levels.size());
    for (std::size_t n = 0; n < chain.levels.size(); ++n)
        slots.push_back(
            {.up = (n % 2 == 0) == (order == ChirpOrder::UpDown), .level = chain.levels[n]});
    const std::vector<ChirpDetection> found =
        detectOnTime(kWideChirp, slotsReceived(slots, {.snr_db = 20.0}), max_report_lag);
    CHECK(found.size() == chain.pairs.size());
    const auto spacing = static_cast<double>(sweepSpacingSamples(kWideChirp));
    for (std::size_t n = 0; n < std::min(found.size(), chain.pairs.size()); ++n) {
        CHECK(found[n].order == order);
        CHECK_NEAR(startOf(found[n]),
                   static_cast<double>(kLead) + static_cast<double>(chain.pairs[n]) * spacing, 2.0);
    }
}

}  // namespace

// In a chain of sweeps one spacing apart, alternating up and down and growing stronger, each pair
// has a stronger rival in the next, and a pair that waited on its rivals' rivals came out after
// reportLag() (the first of four 55,345 samples late). Fed a sample at a time and never finished,
// every chirp is reported within reportLag() of its start: rising chains of 4 and 6 sweeps keep
// their last (strongest) pair, a falling chain of 4 its two pairs, for both orders.
ULTRA_TEST(everyChirpIsReportedWithinItsLagWhateverItsRivals) {
    const std::vector<Chain> chains{{.levels = {0.4, 0.6, 0.8, 1.0}, .pairs = {2}},
                                    {.levels = {0.3, 0.45, 0.6, 0.75, 0.9, 1.0}, .pairs = {4}},
                                    {.levels = {1.0, 0.8, 0.6, 0.4}, .pairs = {0, 2}}};
    for (const ChirpOrder order : kOrders)
        for (const Chain& chain : chains)
            checkChain(chain, order);
}

namespace {

// The one chirp in `audio`, found alike by the default detector and one bounded to `bounded`:
// timing, CFO and strength equal to the filters' rounding.
void checkSameChirps(const std::vector<float>& audio, SampleTime bounded) {
    const std::vector<ChirpDetection> reference = detect(audio);
    const std::vector<ChirpDetection> sooner = detect(audio, bounded);
    CHECK(reference.size() == 1);
    CHECK(sooner.size() == reference.size());
    for (std::size_t n = 0; n < std::min(sooner.size(), reference.size()); ++n) {
        CHECK(sooner[n].order == reference[n].order);
        CHECK_NEAR(startOf(sooner[n]), startOf(reference[n]), 1e-3);
        CHECK_NEAR(sooner[n].cfo_hz, reference[n].cfo_hz, 1e-3);
        CHECK_NEAR(sooner[n].strength / reference[n].strength, 1.0, 1e-4);
    }
}

}  // namespace

// A report bound below the default lag shortens the matched filters' FFT blocks: the wide chirp's
// 24,000 taps go from 65,536-point to 32,768-point blocks, the shortest that holds them. The chirps
// found are the same - at -12 dB, on ITU Poor, and in rival chains fed a sample at a time, within
// the shorter lag - their timing, CFO and strength equal to the filters' rounding.
ULTRA_TEST(aBoundedReportLagFindsTheSameChirpsSooner) {
    const SampleTime unbounded = ChirpDetector(kWideChirp, 1.0).reportLag();
    const std::optional<SampleTime> within =
        ChirpDetector::reportLagWithin(kWideChirp, unbounded - 1);
    CHECK(within.has_value());
    if (!within) return;
    const SampleTime bounded = *within;
    CHECK(bounded == unbounded - 32768);  // a block of 41,537 samples becomes 8,769
    CHECK(ChirpDetector(kWideChirp, 1.0, bounded).reportLag() == bounded);
    CHECK(ChirpDetector::reportLagWithin(kWideChirp, bounded) == within);
    CHECK(ChirpDetector::reportLagWithin(kWideChirp, unbounded) == unbounded);
    const std::vector<Air> airs{
        {.snr_db = -12.0, .cfo_hz = 23.0},
        {.snr_db = 20.0, .cfo_hz = -40.0, .fading = sim::kItuPoor},
    };
    for (Air air : airs) {
        for (const ChirpOrder order : kOrders) {
            for (std::uint64_t seed = 1; seed <= 5; ++seed) {
                air.order = order;
                air.seed = seed;
                checkSameChirps(received(air), bounded);
            }
        }
    }
    const Chain rising{.levels = {0.4, 0.6, 0.8, 1.0}, .pairs = {2}};
    for (const ChirpOrder order : kOrders)
        checkChain(rising, order, bounded);
}

namespace {

// A 500 Hz chirp of each order through `air`: reported within `bound` of its start, and as the
// unbounded detector reads it.
void checkOnTimeAt500Hz(Air air, SampleTime bound) {
    air.geometry = &kNarrowChirp;
    air.quiet_samples = ChirpDetector(kNarrowChirp, 1.0).reportLag() + 1;
    for (const ChirpOrder order : kOrders) {
        air.order = order;
        const std::vector<float> audio = received(air);
        const std::vector<ChirpDetection> all = detect(audio, std::nullopt, kNarrowChirp);
        const std::vector<ChirpDetection> found = detectOnTime(kNarrowChirp, audio, bound);
        CHECK(all.size() == 1 && found.size() == 1);
        if (all.size() != 1 || found.size() != 1) continue;
        CHECK(found[0].order == order);
        CHECK_NEAR(startOf(found[0]), startOf(all[0]), 1e-2);
    }
}

}  // namespace

// A bound under what every rival takes is met by deciding on the rivals known by then, down to
// where the chirp's own second sweep is known; below that it is refused. At 500 Hz, at the bound a
// short call sets (163,968 samples of call and the analytic allowance), every chirp is reported on
// time: over the CFO range, in both orders, at -12 dB and on Poor, where the unbounded detector
// puts it.
ULTRA_TEST(aShortCallsBoundIsMetAt500Hz) {
    constexpr SampleTime kBound = test::kNarrowCallBound;
    CHECK(ChirpDetector::reportLagWithin(kNarrowChirp, kBound) == kBound);
    CHECK(ChirpDetector(kNarrowChirp, 1.0, kBound).reportLag() == kBound);
    SampleTime least = kBound;
    while (ChirpDetector::reportLagWithin(kNarrowChirp, least - 1000))
        least -= 1000;
    CHECK(least < kBound - 20'000);  // room to spare, and an end to it
    CHECK(least > 2 * sweepSpacingSamples(kNarrowChirp));
    const std::vector<Air> airs{{.snr_db = -12.0, .cfo_hz = 23.0},
                                {.snr_db = 0.0, .cfo_hz = 100.0},
                                {.snr_db = 0.0, .cfo_hz = -100.0},
                                {.snr_db = 20.0, .cfo_hz = -40.0, .fading = sim::kItuPoor}};
    for (const Air& air : airs) {
        checkOnTimeAt500Hz(air, kBound);
        checkOnTimeAt500Hz(air, least);
    }
}

// A chirp waits for its rivals from when its second sweep is known, the correlator's lag after that
// sweep's start and the tracker's closing, until it is reported, with no gap. What a station leaves
// its radio alone by (chirpWaiting).
ULTRA_TEST(aChirpHeardWholeWaitsUntilItIsReported) {
    for (const ChirpGeometry* geometry : {&kWideChirp, &kNarrowChirp}) {
        const Air air{.snr_db = 0.0, .seed = 3, .geometry = geometry, .quiet_samples = 240'000};
        const std::vector<float> audio = received(air);
        ChirpDetector detector(*geometry, 1.0);
        std::vector<ChirpDetection> found;
        std::optional<SampleTime> waits;
        for (std::size_t at = 0; at < audio.size() && found.empty(); ++at) {
            detector.push(std::span(audio).subspan(at, 1), found);
            const bool waiting = detector.chirpWaiting(0);
            CHECK(!waits || waiting || !found.empty());
            if (waiting && !waits) waits = static_cast<SampleTime>(at);
        }
        CHECK(waits && found.size() == 1);
        if (!waits || found.empty()) return;
        const SampleTime known =
            found[0].start + sweepSpacingSamples(*geometry) + ChirpCorrelator(*geometry).lag();
        CHECK(*waits > known && *waits <= known + 3 * kChirpMargin);
        CHECK(!detector.chirpWaiting(0));
    }
}

}  // namespace ultra::sync
