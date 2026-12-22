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

// The boundary whose fade carries the most level (the largest |x| the fade and the filter's reach
// cover) and the one whose cut leaves the largest residue.
struct Worst {
    Stopped loudest;
    Stopped residue;
};
Worst worstBoundaries(std::span<const float> audio, std::span<const float> taps, double level) {
    Worst worst;
    double loudest = -1.0;
    for (std::size_t s = kCertifiedCore; s < audio.size(); s += kCertifiedCore) {
        const std::vector<float> tail = stopTail(audio, s, taps);
        const Stopped here{.boundary = s, .residue = std::abs(tail[2 * taps.size() - 1]) / level};
        double local = 0.0;
        for (std::size_t n = s; n < std::min(audio.size(), s + tail.size()); ++n)
            local = std::max(local, static_cast<double>(std::abs(audio[n])));
        if (local > loudest) {
            loudest = local;
            worst.loudest = here;
        }
        if (here.residue > worst.residue.residue) worst.residue = here;
    }
    return worst;
}

// What a neighbour hears of `audio` over its first `samples`, in Hann windows of 50 ms every 25 ms
// (a window's edges add no splatter of their own): the energy summed, and the loudest window's.
struct Heard {
    double energy = 0.0;
    double loudest = 0.0;
};
Heard neighbours(std::span<const float> audio, std::size_t samples, const phy::OfdmGeometry& g) {
    constexpr std::size_t kWindow = 2400;
    Heard heard;
    std::vector<float> window(kWindow);
    for (std::size_t at = 0; at < samples; at += kWindow / 2) {
        for (std::size_t n = 0; n < kWindow; ++n) {
            const double phase = 2.0 * std::numbers::pi * static_cast<double>(n) / kWindow;
            const float x = at + n < audio.size() ? audio[at + n] : 0.0F;
            window[n] = x * static_cast<float>(0.5 - 0.5 * std::cos(phase));
        }
        const AdjacentPowers powers = adjacentChannelPowers(window, g);
        const double here = std::max(powers.below, powers.above);
        heard.energy += here;
        heard.loudest = std::max(heard.loudest, here);
    }
    return heard;
}

// What a stop may add to its neighbours' energy over the same span.
constexpr double kStopAdds = 0.01;

// One rung's burst stopped at its two worst boundaries: the worst residue and mask margin.
struct RungStop {
    double residue = 0.0;
    double margin = 1e9;
};
RungStop stopRung(const phy::OfdmGeometry& g, std::uint8_t r, std::uint64_t seed) {
    RungStop out;
    std::optional<BurstCase> made = burstCase(g, RungCode{r});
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
                static_cast<unsigned>(r), static_cast<unsigned long long>(seed),
                kMaskDbc - adjacentChannelDbc(joined.samples, g),
                kMaskDbc - adjacentChannelDbc(one.samples, g));
    const Heard whole = neighbours(joined.samples, joined.samples.size(), g);
    const Worst worst = worstBoundaries(joined.samples, made->taps, level);
    for (const Stopped& s : {worst.loudest, worst.residue}) {
        const std::vector<float> cut = stoppedAt(joined.samples, s.boundary, made->taps);
        CHECK(std::equal(cut.begin(), cut.begin() + static_cast<std::ptrdiff_t>(s.boundary),
                         joined.samples.begin()));
        const Certificate certificate = certifyBurst(cut, kBurstPeak);
        const double margin = kMaskDbc - adjacentChannelDbc(cut, g);
        out.residue = std::max(out.residue, s.residue);
        out.margin = std::min(out.margin, margin);
        std::printf("%s rung %u at %zu: residue %.2e, worst core %.6f, mask margin %.1f dB\n", name,
                    static_cast<unsigned>(r), s.boundary, s.residue, certificate.worst_core_peak,
                    margin);
        CHECK(certificate.certified);
        // A few symbols' own spread moves a short span's average either way, so the design margin,
        // a transmission's average, is not asked of it: SPEC's mask is, and that the stop adds the
        // neighbours nothing over the same span and clicks no louder than the burst itself.
        const Heard stopped = neighbours(cut, cut.size(), g);
        const Heard unstopped = neighbours(joined.samples, cut.size(), g);
        std::printf("    neighbours' energy %.3f of the unstopped span's, loudest 50 ms %.3f\n",
                    stopped.energy / unstopped.energy, stopped.loudest / whole.loudest);
        CHECK(margin >= 0.0);
        CHECK(stopped.energy <= unstopped.energy * (1.0 + kStopAdds));
        CHECK(stopped.loudest <= whole.loudest);
    }
    return out;
}

// Every OFDM rung on both geometries, thirteen members at `seed` at the reserve's level: stopped
// at the loudest boundary and at the one leaving the largest residue, the prefix is exact, the cut
// burst certifies, keeps SPEC's mask and adds the neighbours nothing.
void stopsKeepTheMask(std::uint64_t seed) {
    for (const phy::OfdmGeometry* g : {&phy::kWideOfdm, &phy::kNarrowOfdm}) {
        RungStop worst;
        for (std::uint8_t r = 1; r <= kMaxRungCode; ++r) {
            const RungStop rung = stopRung(*g, r, seed);
            worst.residue = std::max(worst.residue, rung.residue);
            worst.margin = std::min(worst.margin, rung.margin);
        }
        std::printf("%s seed %llu: worst residue %.2e of the level, worst mask margin %.1f dB\n",
                    *g == phy::kNarrowOfdm ? "500 Hz" : "wide",
                    static_cast<unsigned long long>(seed), worst.residue, worst.margin);
    }
}

}  // namespace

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
