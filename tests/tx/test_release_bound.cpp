// The streamed burst's release invariant (tx.md, What a local read can certify): a core's local
// analytic read differs from the full burst's by at most B times C at every sample, plus each
// transform's rounding.

#include <algorithm>
#include <bit>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "dsp/fft.hpp"
#include "joined_burst.hpp"
#include "phy/ofdm.hpp"
#include "tx/envelope_detail.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/release_bound.hpp"

namespace ultra::tx {

namespace {

constexpr std::size_t kCore = kCertifiedCore;
constexpr std::size_t kGuard = kCertifiedGuard;
// The unit roundoffs: the production whole-burst read is float, the certified local read double.
constexpr double kFloatRoundoff = std::numeric_limits<float>::epsilon() / 2.0;
constexpr double kDoubleRoundoff = std::numeric_limits<double>::epsilon() / 2.0;

double energyOf(std::span<const float> audio, double level) {
    double sum = 0.0;
    for (const float x : audio)
        sum += (static_cast<double>(x) / level) * (static_cast<double>(x) / level);
    return sum;
}

// The analytic read of audio[start, start + kCore) on the core and kGuard either side, zeros past
// the burst's ends; its transform's length into `length`.
std::vector<std::complex<double>> coreRead(std::span<const float> audio, std::size_t start,
                                           std::size_t& length, double& energy) {
    std::vector<float> read(kGuard + kCore + kGuard, 0.0F);
    for (std::size_t n = 0; n < read.size(); ++n) {
        const auto at =
            static_cast<std::ptrdiff_t>(start + n) - static_cast<std::ptrdiff_t>(kGuard);
        if (at >= 0 && static_cast<std::size_t>(at) < audio.size())
            read[n] = audio[static_cast<std::size_t>(at)];
    }
    length = std::bit_ceil(read.size() + 64);
    energy = energyOf(read, kBurstPeak);
    const std::vector<std::complex<double>> z = detail::analyticAtRate<double>(read);
    return {z.begin() + static_cast<std::ptrdiff_t>(kGuard),
            z.begin() + static_cast<std::ptrdiff_t>(kGuard + kCore)};
}

// The burst read whole and core by core: the largest |full - local| over every core's samples, the
// largest excess of it over B times C plus both rounding bounds, and the bounds themselves.
struct CoreReads {
    double worst_difference = 0.0;
    double worst_excess = -std::numeric_limits<double>::infinity();
    double reach = 0.0;
    double full_error = 0.0;
    double local_error = 0.0;
};

CoreReads readCores(std::span<const float> audio, double spread) {
    const std::vector<dsp::Complex> full = detail::analyticAtRate(audio);
    const std::size_t full_length = std::bit_ceil(audio.size() + 64);
    CoreReads out;
    out.full_error = transformErrorBound(full_length, energyOf(audio, kBurstPeak), kFloatRoundoff);
    for (std::size_t start = 0; start < audio.size(); start += kCore) {
        std::size_t local_length = 0;
        double local_energy = 0.0;
        const std::vector<std::complex<double>> local =
            coreRead(audio, start, local_length, local_energy);
        out.reach = spread * (localReadFactor(local_length, kCore, kGuard) +
                              finiteTransformFactor(full_length, audio.size()));
        const double local_error = transformErrorBound(local_length, local_energy, kDoubleRoundoff);
        out.local_error = std::max(out.local_error, local_error);
        const double allowed = out.reach + out.full_error + local_error;
        for (std::size_t n = 0; n < kCore && start + n < audio.size(); ++n) {
            const double d =
                std::abs(std::complex<double>(full[start + n]) - std::complex<double>(local[n])) /
                kBurstPeak;
            out.worst_difference = std::max(out.worst_difference, d);
            out.worst_excess = std::max(out.worst_excess, d - allowed);
        }
    }
    return out;
}

}  // namespace

// A joined wideband burst read whole and core by core (16,384 samples with 16,384 of guard, as
// tx.md measured): at every sample of every core, the full read is within B times C of the core's
// own plus both transforms' rounding bounds. The rounding of the single-precision transforms is
// printed beside B times C: a release can certify only the room the two leave under the PEP.
ULTRA_TEST(aCoresLocalReadIsWithinItsBoundOfTheFullRead) {
    for (const int r : {4, 5}) {
        std::optional<BurstCase> made =
            burstCase(phy::kWideOfdm, RungCode{static_cast<std::uint8_t>(r)});
        CHECK(made.has_value());
        if (!made) continue;
        made->settings.taps = made->taps;
        const Joined j = thirteenMembers(*made, 7);
        const OfdmMembers joined = assembleMembers(j.members, kBurstPeak, made->taps);
        ReleaseBound bound(kBurstPeak);
        CHECK(bound.append(joined.samples));
        const CoreReads reads = readCores(joined.samples, bound.spread());
        std::printf(
            "rung %d: %zu samples, B %.3f, B*C %.6f, worst |full - local| %.6f, rounding "
            "bounds full %.6f local %.6f\n",
            r, joined.samples.size(), bound.spread(), reads.reach, reads.worst_difference,
            reads.full_error, reads.local_error);
        CHECK(reads.worst_excess <= 0.0);
    }
}

// Each joined burst limited to its geometry's level (the PEP less releaseReserve) certifies: every
// core's double read plus B times C stays within kLimitTolerance of the PEP, B within the design
// value. The production read of the same burst agrees (within kPeakReadTolerance, test_ofdm_burst).
ULTRA_TEST(aBurstLimitedToItsLevelCertifiesEveryCore) {
    struct Case {
        const phy::OfdmGeometry* geometry;
        int rung;
    };
    for (const Case c :
         {Case{&phy::kWideOfdm, 4}, Case{&phy::kWideOfdm, 5}, Case{&phy::kNarrowOfdm, 4}}) {
        std::optional<BurstCase> made =
            burstCase(*c.geometry, RungCode{static_cast<std::uint8_t>(c.rung)});
        CHECK(made.has_value());
        if (!made) continue;
        const double level = limitLevel(*c.geometry, kBurstPeak);
        made->settings.taps = made->taps;
        made->settings.peak = level;
        const Joined j = thirteenMembers(*made, 7);
        const OfdmMembers joined = assembleMembers(j.members, level, made->taps);
        const Certificate certificate = certifyBurst(joined.samples, kBurstPeak);
        const double peak = envelopePeak(joined.samples) / kBurstPeak;
        std::printf("%s rung %d: reserve %.5f, worst core %.6f, B %.3f (design %.0f), PEP %.6f\n",
                    *c.geometry == phy::kNarrowOfdm ? "500 Hz" : "wide", c.rung,
                    releaseReserve(*c.geometry), certificate.worst_core_peak, certificate.spread,
                    spreadDesign(*c.geometry), peak);
        CHECK(certificate.certified);
        CHECK(certificate.spread <= spreadDesign(*c.geometry));
        CHECK(peak <= 1.0 + kLimitTolerance);
    }
}

// B is the two prefix sums' ranges, both including zero, the alternating sum's sign following each
// sample's index in the burst: appended in pieces of any length it is the same as appended whole.
// An append that would take B past the allowance is refused and changes nothing.
ULTRA_TEST(theSpreadIsTheSameAppendedInPiecesAndRefusesPastTheAllowance) {
    const std::vector<float> samples{0.5F, -0.25F, 0.75F, 0.5F, -1.0F, 0.25F, 0.125F};
    ReleaseBound whole(0.5);
    CHECK(whole.append(samples));
    ReleaseBound pieces(0.5);
    CHECK(pieces.append(std::span<const float>(samples).first(3)));
    CHECK(pieces.append(std::span<const float>(samples).subspan(3)));
    CHECK(std::abs(whole.spread() - pieces.spread()) < 1e-12);
    // In units of 0.5: ordinary sums 1, 0.5, 2, 3, 1, 1.5, 1.75 (range with zero 3); alternating
    // 1, 1.5, 3, 2, 0, -0.5, -0.25 (range 3.5).
    CHECK(std::abs(whole.spread() - 6.5) < 1e-12);
    ReleaseBound limited(0.5);
    limited.noteCore(1.0, (1.0 + kLimitTolerance - 1.0) / 2.0, 0.0);
    CHECK(std::abs(limited.allowance() - 2.0) < 1e-12);
    CHECK(limited.append(std::span<const float>(samples).first(1)));
    const double before = limited.spread();
    CHECK(!limited.append(std::span<const float>(samples).subspan(1)));
    CHECK(limited.spread() == before && limited.appended() == 1);
}

// The limiter's own top, lifted by a stop's fade, still certifies at the B designed for.
ULTRA_TEST(theReserveHoldsAStopAtTheLimitersTop) {
    for (const phy::OfdmGeometry* geometry : {&phy::kWideOfdm, &phy::kNarrowOfdm}) {
        const double top = limitLevel(*geometry, 1.0) * (1.0 + kLimitTolerance);
        ReleaseBound bound(1.0);
        bound.noteCore(top + 1.2e-4, certifiedFactor(), 1e-11);
        CHECK(bound.allowance() >= spreadDesign(*geometry));
    }
}

}  // namespace ultra::tx
