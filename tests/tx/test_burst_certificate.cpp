// The release bound at different whole-burst transform lengths (tx.md, The reserve).

#include <algorithm>
#include <bit>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "joined_burst.hpp"
#include "ofdm_frames.hpp"
#include "phy/ofdm.hpp"
#include "tx/envelope_detail.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/release_bound.hpp"

namespace ultra::tx {
namespace {

// Whole-burst read in double. Its wrap and rounding are separate from the local read's.
double fullError(std::span<const float> audio, std::size_t transform, double spread) {
    double energy = 0.0;
    for (const auto x : audio) {
        const double normal = x / kBurstPeak;
        energy += normal * normal;
    }
    constexpr double kRoundoff = std::numeric_limits<double>::epsilon() / 2.0;
    return spread * finiteTransformFactor(transform, audio.size()) +
           transformErrorBound(transform, energy, kRoundoff);
}

// Reconcile the offline certificate with independent per-core reads, including the partial
// last core. Each read must cover the whole burst's samples after both transform allowances.
void checkCores(std::span<const float> audio, std::size_t transform) {
    const auto certificate = certifyBurst(audio, kBurstPeak);
    CHECK(certificate.certified);
    const auto full = detail::analyticAtRate<double>(audio);
    const double extra = fullError(audio, transform, certificate.spread);
    double worst = 0.0;
    ReleaseBound bound(kBurstPeak);
    for (std::size_t at = 0; at < audio.size(); at += kCertifiedCore) {
        const auto count = std::min(kCertifiedCore, audio.size() - at);
        const auto read = readCore(audio, at, count, kBurstPeak);
        const double limit = read.peak + read.error + certificate.spread * certifiedFactor();
        CHECK(limit <= 1.0 + kLimitTolerance);
        double measured = 0.0;
        for (std::size_t i = at; i < at + count; ++i)
            measured = std::max(measured, std::abs(full[i]) / kBurstPeak);
        CHECK(measured <= limit + extra);
        bound.noteCore(read.peak, certifiedFactor(), read.error);
        CHECK(bound.append(audio.subspan(at, count)));
        worst = std::max(worst, read.peak);
    }
    CHECK(bound.appended() == audio.size() && bound.spread() == certificate.spread);
    CHECK(bound.spread() <= bound.allowance());
    CHECK(certificate.worst_core_peak == worst);
}

}  // namespace

ULTRA_TEST(theWidebandCertificateCoversEveryCoreAcrossTransformLengths) {
    const auto& geometry = phy::kWideOfdm;
    const auto& taps = ofdmBurstTaps(geometry);
    const double level = limitLevel(geometry, kBurstPeak);
    for (const auto rung : {RungCode{4}, RungCode{9}, RungCode{13}}) {
        const auto frame = designFrame(geometry, rung);
        CHECK(frame.has_value());
        if (!frame) return;
        std::vector<OfdmFrameOnAir> members;
        std::uint64_t state = 101;  // the all-rung streaming fixture's first seed
        std::size_t previous = 0;
        for (const std::size_t count : {1U, 2U, 5U, 13U}) {
            while (members.size() < count) {
                const auto air = seededAir(frame->air.size(), state);
                members.push_back(ofdmBurstMember(frame->tables, rung, air, kBurstPeak));
            }
            const auto batch = assembleMembers(members, level, taps);
            // analyticAtRate pads by 64 samples before rounding up to a power of two.
            constexpr std::size_t kPadding = 64;
            const auto transform = std::bit_ceil(batch.samples.size() + kPadding);
            CHECK(transform > previous);
            previous = transform;
            checkCores(batch.samples, transform);
        }
    }
}

}  // namespace ultra::tx
