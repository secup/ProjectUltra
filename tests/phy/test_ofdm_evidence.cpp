#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "phy/ofdm_evidence.hpp"
#include "phy/ofdm_rx.hpp"

namespace ultra::phy {

namespace {

OfdmTables memberTables(const OfdmGeometry& geometry, const Rung& rung) {
    const auto bits = static_cast<std::size_t>(bitsPerSymbol(rung.modulation));
    return ofdmTables({.geometry = geometry,
                       .modulation = rung.modulation,
                       .pilot_spacing = pilotSpacing(geometry, rung),
                       .air_bits = kOfdmMemberCells * bits});
}

struct ExpectedBin {
    std::size_t total = 0;
    std::size_t erased = 0;
    double sum = 0.0;
};

// Lay out the DATA independently of the roles. Erase one edge and part of
// the other one. Vary the gain on each carrier and perturb every point by
// 1/16 of itself, inside its decision region even at the corners of 64QAM.
void checkGeometry(const OfdmTables& tables) {
    const std::size_t carriers = tables.shape.geometry.carriers;
    const auto& points = tables.constellation.points;
    OfdmSoftCells soft;
    std::vector<ExpectedBin> expected(carriers);
    for (std::size_t i = 0; soft.cells.size() < kOfdmMemberCells; ++i) {
        const std::size_t k = i % carriers;
        const std::size_t s = i / carriers;
        const std::size_t d = tables.shape.pilot_spacing;
        if (s % d == k % d) continue;
        auto& bin = expected[k];
        ++bin.total;
        if (k == 0 || (k + 1 == carriers && s % 2 == 0)) {
            ++bin.erased;
            soft.cells.emplace_back();
            continue;
        }
        const float gain = s % 2 == 0 ? 1.0F : 4.0F;
        const auto sent = points[soft.cells.size() % points.size()];
        soft.cells.push_back({.z = sent * (gain * 1.0625F), .g = gain});
        bin.sum += gain;
    }
    const auto reading = ofdmDataEvidence(tables, soft);
    CHECK(reading.carriers == carriers);
    CHECK_NEAR(reading.hard_evm_db, 20.0 * std::log10(16.0), 0.00002);
    for (std::size_t k = 0; k < carriers; ++k) {
        const auto& bin = reading.bins[k];
        const auto& truth = expected[k];
        CHECK(bin.coded == truth.total && bin.erased == truth.erased);
        const double heard = static_cast<double>(truth.total - truth.erased);
        CHECK_NEAR(bin.sinr, heard > 0.0 ? truth.sum / heard : 0.0, 0.000001);
    }
}

}  // namespace

ULTRA_TEST(memberEvidenceCountsOnlyCodedCellsOnEveryRung) {
    for (const auto& rung : kRungs) {
        if (rung.waveform != Waveform::Ofdm) continue;
        checkGeometry(memberTables(kWideOfdm, rung));
        checkGeometry(memberTables(kNarrowOfdm, rung));
    }
}

ULTRA_TEST(anErasedMemberIsDistinctFromAMissingMeasurement) {
    const auto tables = memberTables(kNarrowOfdm, *rungOfCode({5}));
    OfdmSoftCells soft;
    CHECK(ofdmDataEvidence(tables, soft).carriers == 0);
    soft.cells.resize(kOfdmMemberCells);
    const auto reading = ofdmDataEvidence(tables, soft);
    CHECK(reading.carriers == kNarrowOfdm.carriers);
    CHECK(std::isnan(reading.hard_evm_db));
    std::size_t erased = 0;
    for (const auto& bin : reading.bins) {
        CHECK(bin.coded == bin.erased && bin.sinr == 0.0F);
        erased += bin.erased;
    }
    CHECK(erased == kOfdmMemberCells);
    soft.cells.back().g = -1.0F;
    CHECK(ofdmDataEvidence(tables, soft).carriers == 0);
    soft.cells.back().g = std::numeric_limits<float>::infinity();
    CHECK(ofdmDataEvidence(tables, soft).carriers == 0);
    soft.cells.back() = {.z = {0.0F, std::numeric_limits<float>::quiet_NaN()}, .g = 1.0F};
    CHECK(ofdmDataEvidence(tables, soft).carriers == 0);
}

// The first three 8PSK labels are 0, 1, 7. The last label straddles a
// byte boundary. The first two cells are erased and contribute no power.
ULTRA_TEST(hardDecisionsCanHideErrorsTheReferenceSees) {
    const auto tables = memberTables(kWideOfdm, *rungOfCode({8}));
    OfdmSoftCells soft;
    soft.cells.resize(kOfdmMemberCells);
    std::vector<std::uint8_t> air(tables.shape.air_bits / 8);
    air[0] = 0b00000111;
    air[1] = 0b10000000;
    const auto& points = tables.constellation.points;
    CHECK(std::isnan(ofdmReferenceEvmDb(tables, soft, air)));
    soft.cells[2] = {.z = points[7] * 2.0F, .g = 2.0F};
    CHECK(ofdmReferenceEvmDb(tables, soft, air) == std::numeric_limits<double>::infinity());
    soft.cells[2].z = points[2] * 2.0F;
    const double hard = ofdmDataEvidence(tables, soft).hard_evm_db;
    CHECK(hard == std::numeric_limits<double>::infinity());
    const double ratio = std::norm(std::complex<double>(points[7])) /
                         std::norm(std::complex<double>(points[7] - points[2]));
    CHECK_NEAR(ofdmReferenceEvmDb(tables, soft, air), 10.0 * std::log10(ratio), 0.000001);
    air.pop_back();
    CHECK(std::isnan(ofdmReferenceEvmDb(tables, soft, air)));
}

ULTRA_TEST(aBadMemberLayoutCannotReportPartialEvidence) {
    auto tables = memberTables(kWideOfdm, *rungOfCode({13}));
    OfdmSoftCells soft;
    soft.cells.resize(kOfdmMemberCells);
    --tables.shape.air_bits;
    CHECK(ofdmDataEvidence(tables, soft).carriers == 0);
    ++tables.shape.air_bits;
    tables.roles.back() = static_cast<std::int32_t>(kOfdmMemberCells);
    CHECK(ofdmDataEvidence(tables, soft).carriers == 0);
    tables.roles.pop_back();
    CHECK(ofdmDataEvidence(tables, soft).carriers == 0);
}

// Zero lies exactly between the four inner 16QAM points. The first
// minimum in table order is the reference. A nonzero second cell makes
// the reading sensitive to the ratio of summed energies.
ULTRA_TEST(theEvmMeterSumsPowerBeforeConvertingToDb) {
    const auto tables = memberTables(kWideOfdm, *rungOfCode({9}));
    OfdmSoftCells soft;
    soft.cells.resize(kOfdmMemberCells);
    const auto& points = tables.constellation.points;
    const auto outer = points.front();
    soft.cells.front() = {.z = {}, .g = 2.0F};
    soft.cells.back() = {.z = outer * 4.0F, .g = 4.0F};
    // The corner has nine times the power of an inner point. Only the
    // inner point contributes error, so the ratio is (9 + 1) / 1.
    CHECK_NEAR(ofdmDataEvidence(tables, soft).hard_evm_db, 10.0, 0.00001);
}

}  // namespace ultra::phy
