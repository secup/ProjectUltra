// The safe stop (tx.md, The safe stop): a burst cut at any core boundary and ended by its stop tail
// keeps its prefix exact, its envelope certified within the PEP and its neighbours under the mask;
// the one step it leaves, the residue outside the filter at the tail's end, is reported.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "joined_burst.hpp"
#include "phy/ofdm.hpp"
#include "tx/band_filter.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/release_bound.hpp"
#include "tx/stop_tail.hpp"

namespace ultra::tx {

namespace {

struct Stopped {
    std::size_t boundary = 0;
    double residue = 0.0;  // |x - Hx| where the residue's fade begins, over the level
};

// The burst cut at `boundary` and ended by its stop tail.
std::vector<float> stoppedAt(std::span<const float> audio, std::size_t boundary,
                             std::span<const float> taps) {
    std::vector<float> cut(audio.begin(), audio.begin() + static_cast<std::ptrdiff_t>(boundary));
    const std::vector<float> tail = stopTail(audio, boundary, taps);
    cut.insert(cut.end(), tail.begin(), tail.end());
    return cut;
}

// Where a stream may stop (burst_stream.hpp): after every whole core, the last one shortened so its
// stop still ends inside the burst.
std::vector<std::size_t> stopBoundaries(std::size_t samples, std::size_t stop) {
    std::vector<std::size_t> out;
    std::size_t at = 0;
    while (samples - at > kCertifiedCore) {
        at = std::min(at + kCertifiedCore, samples - stop);
        out.push_back(at);
        if (at == samples - stop) break;
    }
    return out;
}

// The boundary whose fade carries the most level (the largest |x| the fade and the filter's reach
// cover), the one whose cut leaves the largest residue, and the burst's last.
struct Worst {
    Stopped loudest;
    Stopped residue;
    Stopped last;
};
Worst worstBoundaries(std::span<const float> audio, std::span<const float> taps, double level) {
    Worst worst;
    double loudest = -1.0;
    const auto boundaries = stopBoundaries(audio.size(), stopTailSamples(taps.size()));
    CHECK(!boundaries.empty());
    for (const std::size_t s : boundaries) {
        const std::vector<float> tail = stopTail(audio, s, taps);
        const Stopped here{.boundary = s, .residue = std::abs(tail[2 * taps.size() - 1]) / level};
        double local = 0.0;
        for (std::size_t n = s; n < std::min(audio.size(), s + tail.size()); ++n)
            local = std::max(local, static_cast<double>(std::abs(audio[n])));
        if (local > loudest) {
            loudest = local;
            worst.loudest = here;
        }
        if (worst.residue.boundary == 0 || here.residue > worst.residue.residue)
            worst.residue = here;
        worst.last = here;
    }
    return worst;
}

// What the neighbours hear of `audio` from window `first` on, in Hann windows of 50 ms every 25 ms
// (a window's edges add no splatter of their own), silence past its end.
constexpr std::size_t kWindow = 2400;
constexpr std::size_t kHop = kWindow / 2;
std::vector<AdjacentPowers> neighbours(std::span<const float> audio, std::size_t first,
                                       const phy::OfdmGeometry& g) {
    std::vector<AdjacentPowers> heard;
    std::vector<float> window(kWindow);
    for (std::size_t at = first * kHop; at < audio.size(); at += kHop) {
        for (std::size_t n = 0; n < kWindow; ++n) {
            const double phase = 2.0 * std::numbers::pi * static_cast<double>(n) / kWindow;
            const float x = at + n < audio.size() ? audio[at + n] : 0.0F;
            window[n] = x * static_cast<float>(0.5 - 0.5 * std::cos(phase));
        }
        heard.push_back(adjacentChannelPowers(window, g));
    }
    return heard;
}

// The windows that lie whole inside `samples`.
constexpr std::size_t wholeWindows(std::size_t samples) {
    return samples < kWindow ? 0 : (samples - kWindow) / kHop + 1;
}

// A stop against the burst it cut, the worse neighbour's of each: the energy over the windows that
// lie whole inside both, and the loudest window the stop changed over the burst's loudest. Both are
// read at the same places, so neither gains from a finer look.
struct StopHeard {
    double energy = 0.0;
    double loudest = 0.0;
};
// `changed`: the cut's windows from `first` on, `whole` the burst's; the first `common` lie whole
// inside both.
StopHeard compareStop(const std::vector<AdjacentPowers>& whole,
                      const std::vector<AdjacentPowers>& changed, std::size_t first,
                      std::size_t common) {
    StopHeard worse;
    // A cut under one window has none in common; one that changed nothing, nothing to compare.
    const bool comparable = common > 0 && common <= whole.size() && !changed.empty() &&
                            common <= first + changed.size();
    CHECK(comparable);
    if (!comparable) return worse;
    for (const auto side : {&AdjacentPowers::below, &AdjacentPowers::above}) {
        double stopped = 0.0;
        double unstopped = 0.0;
        for (std::size_t k = 0; k < common; ++k) {
            stopped += (k < first ? whole[k] : changed[k - first]).*side;
            unstopped += whole[k].*side;
        }
        const auto quieter = [side](const AdjacentPowers& a, const AdjacentPowers& b) {
            return a.*side < b.*side;
        };
        const double loudest = (*std::ranges::max_element(changed, quieter)).*side;
        const double whole_loudest = (*std::ranges::max_element(whole, quieter)).*side;
        // std::max would drop a ratio that is not a number.
        CHECK(unstopped > 0.0 && whole_loudest > 0.0);
        CHECK(std::isfinite(stopped / unstopped) && std::isfinite(loudest / whole_loudest));
        worse.energy = std::max(worse.energy, stopped / unstopped);
        worse.loudest = std::max(worse.loudest, loudest / whole_loudest);
    }
    return worse;
}
StopHeard stopHeard(std::span<const float> cut, std::size_t boundary,
                    const std::vector<AdjacentPowers>& whole, const phy::OfdmGeometry& g) {
    // The windows before `first` end by the boundary: the cut's are the whole burst's.
    const std::size_t first = boundary < kWindow ? 0 : (boundary - kWindow) / kHop + 1;
    return compareStop(whole, neighbours(cut, first, g), first, wholeWindows(cut.size()));
}

// The PEP every sent sample keeps, with the limit's tolerance.
constexpr double kPepLimit = kBurstPeak * (1.0 + kLimitTolerance);

// What a stop may add to its neighbours' energy over the same span.
constexpr double kStopAdds = 0.01;

// One rung's burst stopped at its two worst boundaries and its last: the worst residue and mask
// margin.
struct RungStop {
    double residue = 0.0;
    double margin = 1e9;
};
RungStop stopRung(const phy::OfdmGeometry& g, RungCode rung, std::uint64_t seed) {
    RungStop out;
    std::optional<BurstCase> made = burstCase(g, rung);
    CHECK(made.has_value());
    if (!made) return out;
    const char* name = g == phy::kNarrowOfdm ? "500 Hz" : "wide";
    const double level = limitLevel(g, kBurstPeak);
    made->settings.taps = made->taps;
    made->settings.peak = level;
    const Joined j = thirteenMembers(*made, seed);
    const OfdmMembers joined = assembleMembers(j.members, level, made->taps);
    // The baselines: the whole burst, and a burst of its first member alone (a short burst's own
    // margin: its head and tail weigh more in a shorter span, stopped or not).
    const OfdmMembers one = assembleMembers(std::span(j.members).first(1), level, made->taps);
    std::printf("%s rung %u seed %llu: mask margin whole %.1f dB, one member %.1f dB\n", name,
                static_cast<unsigned>(rung.value), static_cast<unsigned long long>(seed),
                kMaskDbc - adjacentChannelDbc(joined.samples, g),
                kMaskDbc - adjacentChannelDbc(one.samples, g));
    CHECK(envelopePeak(joined.samples) <= kPepLimit);
    const std::vector<AdjacentPowers> whole = neighbours(joined.samples, 0, g);
    const Worst worst = worstBoundaries(joined.samples, made->taps, level);
    for (const Stopped& s : {worst.loudest, worst.residue, worst.last}) {
        const std::vector<float> cut = stoppedAt(joined.samples, s.boundary, made->taps);
        CHECK(std::equal(cut.begin(), cut.begin() + static_cast<std::ptrdiff_t>(s.boundary),
                         joined.samples.begin()));
        const Certificate certificate = certifyBurst(cut, kBurstPeak);
        const double margin = kMaskDbc - adjacentChannelDbc(cut, g);
        out.residue = std::max(out.residue, s.residue);
        out.margin = std::min(out.margin, margin);
        std::printf("%s rung %u at %zu: residue %.2e, worst core %.6f, mask margin %.1f dB\n", name,
                    static_cast<unsigned>(rung.value), s.boundary, s.residue,
                    certificate.worst_core_peak, margin);
        CHECK(certificate.certified);
        // The certificate reads peaks as the limiter does; this read shares no peak search with it.
        CHECK(envelopePeak(cut) <= kPepLimit);
        // A few symbols' own spread moves a short span's average either way, so the design margin,
        // a transmission's average, is not asked of it: SPEC's mask is, and that the stop adds the
        // neighbours nothing over the same span and clicks no louder than the burst itself.
        const StopHeard heard = stopHeard(cut, s.boundary, whole, g);
        std::printf("    neighbours' energy %.6f of the unstopped span's, loudest 50 ms %.3f\n",
                    heard.energy, heard.loudest);
        CHECK(margin >= 0.0);
        CHECK(heard.energy <= 1.0 + kStopAdds);
        CHECK(heard.loudest <= 1.0);
    }
    return out;
}

// Every OFDM rung on both geometries, thirteen members at `seed` at the reserve's level: stopped
// at the loudest boundary, at the one leaving the largest residue and at the last, the prefix is
// exact, the cut burst certifies, keeps SPEC's mask and adds the neighbours nothing.
void stopsKeepTheMask(std::uint64_t seed) {
    for (const phy::OfdmGeometry* g : {&phy::kWideOfdm, &phy::kNarrowOfdm}) {
        RungStop worst;
        for (const RungCode code : kOfdmRungCodes) {
            const RungStop rung = stopRung(*g, code, seed);
            worst.residue = std::max(worst.residue, rung.residue);
            worst.margin = std::min(worst.margin, rung.margin);
        }
        std::printf("%s seed %llu: worst residue %.2e of the level, worst mask margin %.1f dB\n",
                    *g == phy::kNarrowOfdm ? "500 Hz" : "wide",
                    static_cast<unsigned long long>(seed), worst.residue, worst.margin);
    }
}

}  // namespace

// Each neighbour is weighed alone and the worse one counts: their sum would hide the lower one's
// rise behind the louder upper one. A window past the common span counts for the loudest only.
ULTRA_TEST(aStopIsComparedOneNeighbourAtATime) {
    const std::vector<AdjacentPowers> whole{{.below = 1000.0, .above = 1.0},
                                            {.below = 1000.0, .above = 9.0}};
    const std::vector<AdjacentPowers> stopped{{.below = 900.0, .above = 2.0},
                                              {.below = 900.0, .above = 9.0}};
    const StopHeard both = compareStop(whole, stopped, 0, 2);
    CHECK_NEAR(both.energy, 1.1, 1e-12);
    CHECK_NEAR(both.loudest, 1.0, 1e-12);
    // A rise too small for three decimals is a rise all the same.
    const std::vector<AdjacentPowers> slight{{.below = 900.0, .above = 1.004},
                                             {.below = 900.0, .above = 9.0}};
    CHECK_NEAR(compareStop(whole, slight, 0, 2).energy, 1.0004, 1e-9);
    static_assert(wholeWindows(kWindow - 1) == 0 && wholeWindows(kWindow) == 1 &&
                  wholeWindows(kWindow + 1) == 1 && wholeWindows(kWindow + kHop) == 2);
    std::vector<AdjacentPowers> longer = stopped;
    longer.push_back({.below = 1.0, .above = 10.0});
    const StopHeard past = compareStop(whole, longer, 0, 2);
    CHECK_NEAR(past.energy, 1.1, 1e-12);
    CHECK_NEAR(past.loudest, 10.0 / 9.0, 1e-12);
}

// A test per seed: each renders its 13 members on every rung of both geometries through the full
// per-frame path, so one test for all five held a whole shard in a debug build.
ULTRA_TEST(aBurstStoppedAtAnyBoundaryCertifiesAndKeepsTheMaskAtSeed7) {
    stopsKeepTheMask(7);
}
ULTRA_TEST(aBurstStoppedAtAnyBoundaryCertifiesAndKeepsTheMaskAtSeed11) {
    stopsKeepTheMask(11);
}
ULTRA_TEST(aBurstStoppedAtAnyBoundaryCertifiesAndKeepsTheMaskAtSeed23) {
    stopsKeepTheMask(23);
}
ULTRA_TEST(aBurstStoppedAtAnyBoundaryCertifiesAndKeepsTheMaskAtSeed31) {
    stopsKeepTheMask(31);
}
ULTRA_TEST(aBurstStoppedAtAnyBoundaryCertifiesAndKeepsTheMaskAtSeed43) {
    stopsKeepTheMask(43);
}

}  // namespace ultra::tx
