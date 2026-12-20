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
#include "ofdm_frames.hpp"
#include "phy/ofdm.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/tx_job.hpp"

namespace ultra::tx {

namespace {

// The largest |a - b| over `length` samples, b read `shift` samples later.
double worstDifference(std::span<const float> a, std::span<const float> b, std::size_t length,
                       std::ptrdiff_t shift) {
    double worst = 0.0;
    for (std::size_t n = 0; n < length; ++n) {
        const auto m = static_cast<std::ptrdiff_t>(n) + shift;
        worst =
            std::max(worst, static_cast<double>(std::abs(a[n] - b[static_cast<std::size_t>(m)])));
    }
    return worst;
}

}  // namespace

// Each member of a rendered burst sits where sync's places say (rx reads it there), shifted by
// the filter's precursor: member k's body (its LTS pair and data, the joins' few samples aside)
// is that member rendered alone, to within the join pass's tolerance-sized cuts, and one sample
// off it is not. The burst is layout.total long and reaches its PEP.
ULTRA_TEST(aBurstsMembersSitAtSyncsPlaces) {
    for (const phy::OfdmGeometry* g : {&phy::kWideOfdm, &phy::kNarrowOfdm}) {
        const RungCode rung{8};
        std::optional<BurstCase> made = burstCase(*g, rung);
        CHECK(made.has_value());
        if (!made) continue;
        BurstCase& c = *made;
        c.settings.taps = c.taps;
        const OfdmBurst burst =
            ofdmBurst(c.frame.tables, rung, c.airs, sync::ChirpOrder::UpDown, kBurstPeak);
        const OfdmBurstLayout& layout = burst.layout;
        CHECK(burst.samples.size() == layout.total);
        CHECK(layout.lead == (c.taps.size() - 1) / 2);
        const std::size_t symbol = phy::symbolSamples(*g);
        double worst_aligned = 0.0;
        double least_shifted = 1e9;
        for (std::size_t k = 1; k < kMembers; ++k) {
            const OfdmFrameOnAir alone = ofdmFrameOnAir(c.frame.tables, c.airs[k], c.settings);
            const std::size_t at = layout.lead + layout.places.memberStart(k) + symbol;
            const std::size_t length = layout.places.member_samples - 2 * symbol;
            const std::span<const float> mine(burst.samples.data() + at, length + 1);
            const std::span<const float> own(alone.samples.data() + alone.frame_start + symbol,
                                             length + 1);
            worst_aligned = std::max(worst_aligned, worstDifference(mine, own, length, 0));
            least_shifted = std::min(least_shifted, worstDifference(mine, own, length, 1));
        }
        const double pep = envelopePeak(burst.samples);
        std::printf(
            "fft %zu: %zu members, total %zu, lead %zu, aligned diff %.2e, one sample off "
            "%.2e, PEP %.4f x the peak\n",
            g->fft_size, kMembers, layout.total, layout.lead, worst_aligned / kBurstPeak,
            least_shifted / kBurstPeak, pep / kBurstPeak);
        CHECK(worst_aligned <= 0.02 * kBurstPeak);
        CHECK(least_shifted >= 0.1 * kBurstPeak);
        CHECK(pep <= kBurstPeak * (1.0 + kLimitTolerance));
    }
}

// A Short anchor shortens the burst by the two chirps' difference alone: the head opens with the
// Short dual chirp, and every member after the head is where sync's Short places say, the Full
// burst's member to within the join pass's cuts.
ULTRA_TEST(aShortAnchorShortensTheBurstByTheChirpsAlone) {
    const RungCode rung{8};
    std::optional<BurstCase> made = burstCase(phy::kWideOfdm, rung);
    CHECK(made.has_value());
    if (!made) return;
    BurstCase& c = *made;
    c.settings.taps = c.taps;
    const auto burst_at = [&](sync::ChirpLength anchor) {
        const OfdmBurstAirs airs{
            .descriptor = {}, .members = c.airs, .anchored = true, .anchor = anchor};
        return ofdmBurst(c.frame.tables, rung, airs, sync::ChirpOrder::UpDown, kBurstPeak);
    };
    const OfdmBurst full = burst_at(sync::ChirpLength::Full);
    const OfdmBurst brief = burst_at(sync::ChirpLength::Short);
    const std::size_t saved =
        sync::anchorSamples(sync::ofdmChirp(phy::kWideOfdm)) -
        sync::anchorSamples(sync::ofdmChirp(phy::kWideOfdm, sync::ChirpLength::Short));
    CHECK(saved > 0 && brief.samples.size() == brief.layout.total);
    CHECK(brief.layout.total + saved == full.layout.total);
    const OfdmKeyDown head = ofdmKeyDown(c.frame.tables, c.airs[0], sync::ChirpOrder::UpDown,
                                         c.settings, sync::ChirpLength::Short);
    CHECK(head.frame_start - head.chirp_start ==
          sync::dualChirp(sync::kWideShortChirp, 1.0).size());
    const std::size_t symbol = phy::symbolSamples(phy::kWideOfdm);
    double worst = 0.0;
    for (std::size_t k = 1; k < kMembers; ++k) {
        const std::size_t at = brief.layout.lead + brief.layout.places.memberStart(k) + symbol;
        CHECK(at + saved == full.layout.lead + full.layout.places.memberStart(k) + symbol);
        const std::size_t length = brief.layout.places.member_samples - 2 * symbol;
        const std::span<const float> mine(brief.samples.data() + at, length);
        const std::span<const float> theirs(full.samples.data() + at + saved, length);
        worst = std::max(worst, worstDifference(mine, theirs, length, 0));
    }
    CHECK(worst <= 0.02 * kBurstPeak);
}

// renderJob's OfdmBurst is ofdmBurst after the lead-in.
ULTRA_TEST(anOfdmBurstJobIsTheBurst) {
    const RungCode rung{8};
    const std::optional<BurstCase> made = burstCase(phy::kWideOfdm, rung);
    CHECK(made.has_value());
    if (!made) return;
    const BurstCase& c = *made;
    TxJob job;
    job.shape = TxShape::OfdmBurst;
    job.band = Band::Wide;
    job.rung = rung;
    job.order = sync::ChirpOrder::DownUp;
    for (const std::vector<std::uint8_t>& air : c.airs)
        job.frames.push_back({c.frame.tables.shape.modulation, air, c.frame.tables.shape.air_bits});
    const std::vector<float> burst =
        ofdmBurst(c.frame.tables, rung, c.airs, sync::ChirpOrder::DownUp, kBurstPeak).samples;
    const std::vector<float> rendered = renderJob(job, kBurstPeak, 960);
    CHECK(rendered.size() == burst.size() + 960);
    CHECK(std::equal(burst.begin(), burst.end(), rendered.begin() + 960));
}

// The join pass stops at a run that would repeat the last (limitEnvelope): 13 wideband members at
// rung 4, whose joins pass the PEP by up to 1.11 in an LTS span, floor the references' run level at
// 0 by the fourth run, and from the eighth nothing moves. It spent all 16 runs repeating it, the
// same output for ~0.4 s more.
ULTRA_TEST(aJoinPassStopsWhenARunChangesNothing) {
    const RungCode rung{4};
    std::optional<BurstCase> made = burstCase(phy::kWideOfdm, rung);
    CHECK(made.has_value());
    if (!made) return;
    BurstCase& c = *made;
    c.settings.taps = c.taps;
    std::uint64_t state = 7;
    constexpr std::size_t kJoined = 13;
    std::vector<OfdmFrameOnAir> members;
    members.reserve(kJoined);
    for (std::size_t k = 0; k < kJoined; ++k)
        members.push_back(
            ofdmFrameOnAir(c.frame.tables, seededAir(c.frame.air.size(), state), c.settings));
    const OfdmMembers joined = assembleMembers(members, kBurstPeak, c.taps);
    std::printf("13 members at rung 4: %d runs, reached %d, PEP %.4f x the peak\n",
                joined.join.runs, static_cast<int>(joined.join.reached),
                joined.join.peak_over_level);
    CHECK(joined.join.runs < kLimitRuns);
}

// Each symbol's energy in the joined burst over the members' own, in dB.
double energyChangeDb(const Joined& j, const OfdmMembers& joined, std::size_t from,
                      std::size_t length) {
    double before = 0.0;
    double after = 0.0;
    for (std::size_t n = from; n < from + length; ++n) {
        before += static_cast<double>(j.summed[n]) * j.summed[n];
        after += static_cast<double>(joined.samples[n]) * joined.samples[n];
    }
    return 10.0 * std::log10(after / before);
}

// The receiver estimates a member's channel on its LTS and its pilots together, and meters its SNR
// on the LTS (Mac on da41880f): a join that moves the first data symbol's level against the LTS
// steps the estimate there and biases the meter by the step. Corrected one join at a time, the
// step stays inside the meter's own spread (0.05 dB) and the second data symbol is untouched; the
// whole-burst pass it replaced stepped them 0.12-0.59 dB and moved every symbol. (Cutting the LTS's
// excess at its source instead, in the previous member's data, was measured and dropped: clipped
// it took that member's last symbol down 1.4 dB, solved for the least-energy data change +20 dB.)
ULTRA_TEST(aJoinKeepsTheLtsToDataScale) {
    constexpr double kMeterSpreadDb = 0.05;
    const std::size_t symbol = phy::symbolSamples(phy::kWideOfdm);
    for (const int r : {4, 5}) {
        std::optional<BurstCase> made =
            burstCase(phy::kWideOfdm, RungCode{static_cast<std::uint8_t>(r)});
        CHECK(made.has_value());
        if (!made) continue;
        made->settings.taps = made->taps;
        for (const std::uint64_t seed : {7U, 11U, 23U}) {
            const Joined j = thirteenMembers(*made, seed);
            const OfdmMembers joined = assembleMembers(j.members, kBurstPeak, made->taps);
            double step = 0.0;
            double second = 0.0;
            for (std::size_t k = 1; k < joined.frame_starts.size(); ++k) {
                const std::size_t lts = joined.frame_starts[k];
                const std::size_t data = lts + j.members[k].lts_samples;
                step = std::max(step, std::abs(energyChangeDb(j, joined, data, symbol) -
                                               energyChangeDb(j, joined, lts, data - lts)));
                second =
                    std::max(second, std::abs(energyChangeDb(j, joined, data + symbol, symbol)));
            }
            std::printf(
                "rung %d seed %llu: LTS-to-data step %.4f dB, second symbol %.5f dB, "
                "PEP %.4f x the peak, %zu LTS samples cut\n",
                r, static_cast<unsigned long long>(seed), step, second, joined.join.peak_over_level,
                joined.join.reference_samples_cut);
            CHECK(step < kMeterSpreadDb);
            CHECK(second < 1e-3);
        }
    }
}

// How far the limiter's local peak read may sit from the transform's (test_ofdm_mask.cpp).
constexpr double kBurstPeakReadTolerance = 1e-3;

// tx.md's six fixed wideband checks (13 members, rungs 4 and 5, seeds 7, 11 and 23): after the
// runs, the phase correction takes every join to the PEP, so no whole-burst gain is needed (a
// stream cannot apply one to samples already sent). Read with the production fourfold transform;
// the band stays inside the six bursts' measured -50 dBc.
ULTRA_TEST(everyJoinReachesThePepWithoutAWholeBurstGain) {
    constexpr double kAdjacentDbc = -50.0;
    for (const int r : {4, 5}) {
        std::optional<BurstCase> made =
            burstCase(phy::kWideOfdm, RungCode{static_cast<std::uint8_t>(r)});
        CHECK(made.has_value());
        if (!made) continue;
        made->settings.taps = made->taps;
        for (const std::uint64_t seed : {7U, 11U, 23U}) {
            const Joined j = thirteenMembers(*made, seed);
            const OfdmMembers joined = assembleMembers(j.members, kBurstPeak, made->taps);
            const double peak = envelopePeak(joined.samples) / kBurstPeak;
            const double adjacent = adjacentChannelDbc(joined.samples, phy::kWideOfdm);
            std::printf(
                "rung %d seed %llu: PEP %.8f x the peak, %d runs, %d phase pulses, %.3f dBc\n", r,
                static_cast<unsigned long long>(seed), peak, joined.join.runs,
                joined.join.phase_corrections, adjacent);
            // The limiter stops on its own local read; the production read of the same samples
            // sits within kBurstPeakReadTolerance of it (theLocalPeakReadMatchesTheTransform).
            CHECK(joined.join.reached && joined.join.peak_over_level <= 1.0 + kLimitTolerance);
            CHECK(std::abs(peak / joined.join.peak_over_level - 1.0) <= kBurstPeakReadTolerance);
            CHECK(adjacent <= kAdjacentDbc);
        }
    }
}

// Every sample beyond two of the taps' reach from a join is the members' own: they were limited
// alone, and a join's cuts (within one reach) regrow the envelope no farther than one more.
ULTRA_TEST(theJoinPassLeavesEverySampleFarFromAJoin) {
    std::optional<BurstCase> made = burstCase(phy::kWideOfdm, RungCode{4});
    CHECK(made.has_value());
    if (!made) return;
    made->settings.taps = made->taps;
    const Joined j = thirteenMembers(*made, 7);
    const OfdmMembers joined = assembleMembers(j.members, kBurstPeak, made->taps);
    CHECK(joined.samples.size() == j.summed.size());
    const std::size_t reach = 2 * (made->taps.size() - 1);
    std::size_t far = 0;
    std::size_t near_moved = 0;
    for (std::size_t n = 0; n < j.summed.size(); ++n) {
        const bool near = std::any_of(j.joins.begin(), j.joins.end(), [&](const SampleSpan& s) {
            return n + reach >= s.start && n < s.start + s.length + reach;
        });
        if (near) {
            near_moved += joined.samples[n] != j.summed[n];
            continue;
        }
        ++far;
        CHECK(joined.samples[n] == j.summed[n]);
    }
    CHECK(far > j.summed.size() / 2);
    CHECK(near_moved > 0);
}

// Both held bands design (Mac on 3df290a3): ofdmBurst's taps come from them, and empty taps would
// wrap the layout's lead. Their supports are link.md's: 1,772 samples wideband at T 100, 3,536 at
// 500 Hz at T 50, so the lead is half of each.
ULTRA_TEST(theHeldBandsDesign) {
    for (const phy::OfdmGeometry* g : {&phy::kWideOfdm, &phy::kNarrowOfdm}) {
        const std::optional<std::vector<float>> taps =
            bandFilterTaps(ofdmBand(*g, sync::ofdmChirp(*g)));
        CHECK(taps.has_value());
        if (!taps) continue;
        const std::size_t support = *g == phy::kNarrowOfdm ? 3536 : 1772;
        CHECK(taps->size() == support + 1);
        const std::optional<phy::OfdmShape> member = phy::ofdmShape(*g, {8}, 7776);
        CHECK(member.has_value());
        if (!member) continue;
        const OfdmBurstLayout layout = ofdmBurstLayout(*member, kMembers);
        CHECK(layout.lead == support / 2);
        CHECK(layout.total == layout.places.end() + support);
    }
}

// The exhausted-join fallback (Codex on 3df290a3): a key-down whose envelope ends over the peak
// (a join that ran out of runs at 1.02, say) comes down by one gain to the peak exactly, every
// sample by the same factor, nothing moved or cut; one already under it is untouched.
ULTRA_TEST(aBurstOverItsPeakComesDownByOneGain) {
    std::vector<float> over(8192);
    for (std::size_t n = 0; n < over.size(); ++n)
        over[n] = static_cast<float>(
            1.02 * kBurstPeak *
            std::sin(2.0 * std::numbers::pi * 256.0 * static_cast<double>(n) / 8192.0) *
            (n % 3 == 0 ? 1.0 : 0.8));
    const std::vector<float> before = over;
    const double gain = holdPeak(over, kBurstPeak);
    CHECK(gain < 1.0);
    CHECK(over.size() == before.size());
    CHECK(std::abs(envelopePeak(over) - kBurstPeak) < 1e-6 * kBurstPeak);
    for (std::size_t n = 0; n < over.size(); ++n)
        CHECK(std::abs(over[n] - static_cast<float>(before[n] * gain)) < 1e-7F);
    std::vector<float> under = before;
    for (float& s : under)
        s *= 0.5F;
    const std::vector<float> kept = under;
    CHECK(holdPeak(under, kBurstPeak) == 1.0 && under == kept);
}

}  // namespace ultra::tx
