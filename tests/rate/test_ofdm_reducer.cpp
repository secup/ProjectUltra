#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <span>
#include <vector>

#include "check.hpp"
#include "phy/ofdm_rx.hpp"
#include "rate/ofdm_reducer.hpp"
#include "rx/data_shape.hpp"

namespace ultra::rate {

namespace {

using Geometry = phy::OfdmGeometry;
using Powers = std::array<phy::OfdmPowers, phy::kOfdmDataRungs.size()>;

// Sources have pilot P=2, D=1/8, except rung 9 with P=4. The first DATA carrier has
// P=2 and the others P=1, all with D=1/4. The last rung doubles P.
std::optional<OfdmReducer> makeReducer(const Geometry& g) {
    std::vector<double> data(g.carriers, 1.0);
    std::vector<double> last(g.carriers, 2.0);
    data.front() = 2.0;
    last.front() = 4.0;
    const std::vector<double> distortion(g.carriers, 0.25);
    const std::vector<double> pilots(g.carriers, 2.0);
    const std::vector<double> stronger(g.carriers, 4.0);
    const std::vector<double> floor(g.carriers, 0.125);
    Powers powers{};
    powers.fill({data, distortion, pilots, floor});
    for (std::size_t i = 0; i < powers.size(); ++i)
        if (phy::kOfdmDataRungs[i] == RungCode{9}) powers[i].pilot_coherent = stronger;
    powers.back().data_coherent = last;
    return OfdmReducer::make(g, powers);
}

phy::OfdmSoftCells gains(float gain) {
    phy::OfdmSoftCells soft;
    soft.cells.resize(phy::kOfdmMemberCells);
    for (auto& cell : soft.cells)
        cell.g = gain;
    return soft;
}

void checkMissing(const phy::MemberInformation& member) {
    CHECK(member.censored_cells == 0);
    for (const double value : member.per_bit)
        CHECK(std::isnan(value));
}

// Two different pilot gains on the same carrier, paired with erasures
// on the rest. The two gains contribute separately at each target.
void checkFade(const OfdmReducer& reducer, const Geometry& g, RungCode source) {
    const auto member = rx::ofdmDataShape(g, source);
    CHECK(member);
    if (!member) return;
    const auto tables = phy::ofdmTables(member->shape);
    auto soft = gains(0.0F);
    std::size_t heard = 0;
    for (std::size_t i = 0; i < tables.roles.size(); i += g.carriers) {
        if (tables.roles[i] < 0) continue;
        soft.cells[static_cast<std::size_t>(tables.roles[i])].g = heard == 0 ? 2.0F : 8.0F;
        if (++heard == 2) break;
    }
    CHECK(heard == 2);
    const auto result = reducer.reduce(g, source, tables, soft);
    CHECK(result.censored_cells == 0);
    // With the DATA floor added, the denominators are 9/8 and 3/8,
    // or 17/8 and 5/8 on the stronger source.
    const bool stronger = source == RungCode{9};
    for (std::size_t j = 0; j < phy::kOfdmDataRungs.size(); ++j) {
        const auto target = phy::kOfdmDataRungs[j];
        const auto* rung = rungOfCode(target);
        CHECK(rung != nullptr);
        if (!rung) return;
        const phy::InformationCurve curve(rung->modulation);
        const double p = target == phy::kOfdmDataRungs.back() ? 4.0 : 2.0;
        const double expected =
            (curve.at(p / (stronger ? 2.125 : 1.125)) + curve.at(p / (stronger ? 0.625 : 0.375))) /
            phy::kOfdmMemberCells;
        CHECK_NEAR(result.per_bit[j], expected, 1e-14);
    }
}

}  // namespace

ULTRA_TEST(translateIndividualCellsBeforePoolingOnEveryOfdmRung) {
    for (const auto& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const auto reducer = makeReducer(g);
        CHECK(reducer);
        if (!reducer) return;
        for (const auto code : phy::kOfdmDataRungs)
            checkFade(*reducer, g, code);
    }
}

ULTRA_TEST(censorOncePerCellAndKeepTheTargetCeiling) {
    for (const auto& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const auto reducer = makeReducer(g);
        const auto member = rx::ofdmDataShape(g, {13});
        CHECK(reducer && member);
        if (!reducer || !member) return;
        const auto tables = phy::ofdmTables(member->shape);
        auto soft = gains(16.0F);  // exactly on the source pilot ceiling
        soft.cells.front().g = 32.0F;
        const auto result = reducer->reduce(g, {13}, tables, soft);
        CHECK(result.censored_cells == phy::kOfdmMemberCells);

        std::size_t first = 0;
        for (std::size_t i = 0; i < tables.roles.size(); i += g.carriers)
            if (tables.roles[i] >= 0) ++first;
        const phy::InformationCurve curve(Modulation::Qam64);
        const double expected =
            (static_cast<double>(first) * curve.at(16.0) +
             static_cast<double>(phy::kOfdmMemberCells - first) * curve.at(8.0)) /
            phy::kOfdmMemberCells;
        CHECK_NEAR(result.per_bit.back(), expected, 1e-12);
        const auto priced = reducer->equivalent(result, {13});
        CHECK(priced.limit == phy::CurveLimit::None);
        CHECK_NEAR(priced.db, curve.inverse(expected).db, 1e-9);

        soft.cells.back().g = 0.0F;
        CHECK(reducer->reduce(g, {13}, tables, soft).censored_cells == phy::kOfdmMemberCells - 1);
    }
}

ULTRA_TEST(aMissingReductionIsDistinctFromACompleteFade) {
    const auto& g = phy::kWideOfdm;
    const auto reducer = makeReducer(g);
    const auto member = rx::ofdmDataShape(g, {5});
    CHECK(reducer && member);
    if (!reducer || !member) return;
    auto tables = phy::ofdmTables(member->shape);
    auto soft = gains(0.0F);
    const auto outage = reducer->reduce(g, {5}, tables, soft);
    for (const double value : outage.per_bit)
        CHECK(value == 0.0);
    CHECK(outage.censored_cells == 0);
    CHECK(reducer->equivalent(outage, {5}).limit == phy::CurveLimit::Low);
    CHECK(reducer->equivalent(outage, {1}).limit == phy::CurveLimit::Invalid);
    CHECK(reducer->equivalent({}, {5}).limit == phy::CurveLimit::Invalid);

    checkMissing({});
    checkMissing(reducer->reduce(g, {5}, tables, {}));
    checkMissing(reducer->reduce(g, {1}, tables, soft));
    checkMissing(reducer->reduce(g, {13}, tables, soft));
    checkMissing(reducer->reduce(phy::kNarrowOfdm, {5}, tables, soft));
    for (const float bad :
         {-1.0F, std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN()}) {
        soft.cells.back().g = bad;
        checkMissing(reducer->reduce(g, {5}, tables, soft));
    }
    soft.cells.back().g = 1.0F;
    tables.roles.front() = 100000;
    checkMissing(reducer->reduce(g, {5}, tables, soft));
}

ULTRA_TEST(aReducerRequiresExactlyOneCompleteTablePerTarget) {
    const auto& g = phy::kNarrowOfdm;
    const std::vector<double> unit(g.carriers, 1.0);
    const std::vector<double> zero(g.carriers, 0.0);
    Powers powers{};
    powers.fill({unit, zero, unit, zero});
    CHECK(!OfdmReducer::make(g, {}));
    CHECK(!OfdmReducer::make(g, std::span(powers).first(powers.size() - 1)));
    powers.back().pilot_coherent = {};
    CHECK(!OfdmReducer::make(g, powers));
}

}  // namespace ultra::rate
