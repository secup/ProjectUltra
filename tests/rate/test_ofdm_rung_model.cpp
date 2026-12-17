#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "phy/ofdm_rx.hpp"
#include "rate/ofdm_rung_model.hpp"
#include "rx/data_shape.hpp"

namespace ultra::rate {

namespace {

using Geometry = phy::OfdmGeometry;

std::optional<OfdmRungModel> model(const Geometry& geometry, RungCode code, double p, double d) {
    const std::vector<double> signal(geometry.carriers, p);
    const std::vector<double> distortion(geometry.carriers, d);
    return OfdmRungModel::make(geometry, code, {signal, distortion, signal, distortion});
}

// Follow the real meter with a constant unit symbol. Every cell reports
// the same gain, independent of the trial constellation.
phy::OfdmDataEvidence flat(const Geometry& geometry, RungCode code, float gain) {
    const auto shape = rx::ofdmDataShape(geometry, code);
    CHECK(shape);
    if (!shape) return {};
    const auto tables = phy::ofdmTables(shape->shape);
    phy::OfdmSoftCells soft;
    soft.cells.resize(phy::kOfdmMemberCells);
    for (auto& cell : soft.cells) {
        cell.g = gain;
        cell.z = gain * tables.constellation.points.front();
    }
    return phy::ofdmDataEvidence(tables, soft);
}

void checkFlat(const Geometry& geometry, RungCode code) {
    const auto source = model(geometry, code, 2.0, 0.125);
    CHECK(source);
    if (!source) return;
    const auto data = flat(geometry, code, 4.0F);
    const auto result = source->decodeFrom(*source, data);
    const auto meter = source->meterFrom(*source, data);
    CHECK(result && meter);
    if (!result || !meter) return;
    CHECK(result->information == meter->information);
    CHECK(result->heard == phy::kOfdmMemberCells);
    CHECK(result->censored == 0);
    CHECK(result->snr.limit == phy::CurveLimit::None);
    CHECK(std::abs(result->snr.db - dbFromPowerRatio(4.0)) < 1e-9);
}

}  // namespace

ULTRA_TEST(aFlatMemberKeepsItsSinrOnEveryOfdmRung) {
    for (const auto& g : {phy::kWideOfdm, phy::kNarrowOfdm})
        for (const auto& rung : kRungs)
            if (rung.waveform == Waveform::Ofdm) checkFlat(g, rung.code);
}

ULTRA_TEST(eachCarrierChangesPowerBeforeTheTargetInformationIsPooled) {
    for (const auto& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const auto source = model(g, {4}, 2.0, 0.125);
        auto data = flat(g, {4}, 4.0F);
        auto& first = data.bins.front();
        first.erased = first.coded;
        first.sinr = 0.0F;
        auto& last = data.bins[g.carriers - 1];
        ++last.erased;
        last.sinr = 8.0F;

        // For the interior q = 2/4 - 1/8 = 3/8. On the last carrier q = 1/8.
        // The target has SINR 1/(3/8 + 1/8) = 2 and 3/(1/8 + 1/4) = 8.
        std::vector<double> p(g.carriers, 1.0);
        std::vector<double> d(g.carriers, 0.125);
        p.back() = 3.0;
        d.back() = 0.25;
        const auto target = OfdmRungModel::make(g, {13}, {p, d, p, d});
        CHECK(source && target);
        if (!source || !target) return;
        p.back() = 0.0;
        d.back() = 0.0;
        const auto result = target->decodeFrom(*source, data);
        CHECK(result);
        if (!result) return;
        const phy::InformationCurve curve(Modulation::Qam64);
        const auto cells = phy::kOfdmMemberCells;
        const double middle = static_cast<double>(cells - first.coded - last.coded);
        const double edge = static_cast<double>(last.coded - 1);
        const double expected = (middle * curve.at(2.0) + edge * curve.at(8.0)) / cells;
        CHECK(result->heard == cells - first.erased - last.erased);
        CHECK(result->censored == 0);
        CHECK(std::abs(result->information - expected) < 1e-14);
        CHECK(std::abs(result->snr.db - curve.inverse(expected).db) < 1e-9);
    }
}

ULTRA_TEST(theMeterReadsPilotsEvenWhenTheSourceAndTargetRungMatch) {
    for (const auto& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const std::vector<double> p(g.carriers, 2.0);
        const std::vector<double> d(g.carriers, 0.125);
        const std::vector<double> u(g.carriers, 1.0);
        const std::vector<double> v(g.carriers, 0.25);
        const auto source = OfdmRungModel::make(g, {4}, {u, v, p, d});
        const auto target = OfdmRungModel::make(g, {13}, {p, v, u, d});
        CHECK(source && target);
        if (!source || !target) return;
        const auto reading = flat(g, {4}, 4.0F);
        // The pilot reading gives q = 2/4 - 1/8 = 3/8 on both candidates.
        const auto same = source->meterFrom(*source, reading);
        const auto held = source->decodeFrom(*source, reading);
        const auto meter = target->meterFrom(*source, reading);
        const auto data = target->decodeFrom(*source, reading);
        CHECK(same && held && meter && data);
        if (!same || !held || !meter || !data) return;
        CHECK(std::abs(same->snr.db - dbFromPowerRatio(4.0)) < 1e-9);
        CHECK(std::abs(held->snr.db - dbFromPowerRatio(1.6)) < 1e-9);
        CHECK(std::abs(meter->snr.db - dbFromPowerRatio(2.0)) < 1e-9);
        CHECK(std::abs(data->snr.db - dbFromPowerRatio(3.2)) < 1e-9);
    }
}

ULTRA_TEST(anUnresolvedDistortionFloorCannotBuyAGain) {
    const auto& g = phy::kWideOfdm;
    const auto source = model(g, {5}, 1.0, 0.25);
    const auto better = model(g, {8}, 8.0, 0.0);
    const auto worse = model(g, {9}, 1.0, 0.5);
    CHECK(source && better && worse);
    if (!source || !better || !worse) return;
    for (const float gain : {4.0F, 8.0F}) {
        const auto data = flat(g, {5}, gain);
        const auto hold = source->meterFrom(*source, data);
        const auto actual = source->decodeFrom(*source, data);
        const auto up = better->decodeFrom(*source, data);
        const auto down = worse->decodeFrom(*source, data);
        CHECK(hold && actual && up && down);
        if (!hold || !actual || !up || !down) return;
        CHECK(std::abs(actual->snr.db - dbFromPowerRatio(4.0)) < 1e-9);
        CHECK(hold->censored == g.carriers);
        CHECK(up->censored == g.carriers);
        CHECK(down->censored == g.carriers);
        CHECK(std::abs(hold->snr.db - dbFromPowerRatio(gain)) < 1e-9);
        CHECK(std::abs(up->snr.db - hold->snr.db) < 1e-9);
        CHECK(std::abs(down->snr.db - dbFromPowerRatio(2.0)) < 1e-9);
    }
}

ULTRA_TEST(aMeasuredOutageAndAnAbsentObservationStayDistinct) {
    const auto& g = phy::kNarrowOfdm;
    const auto source = model(g, {5}, 1.0, 0.0);
    const auto other = model(phy::kWideOfdm, {5}, 1.0, 0.0);
    CHECK(source && other);
    if (!source || !other) return;
    auto data = flat(g, {5}, 0.0F);
    const auto erased = source->decodeFrom(*source, data);
    CHECK(erased);
    if (!erased) return;
    CHECK(erased->information == 0.0 && erased->heard == 0);
    CHECK(erased->snr.limit == phy::CurveLimit::Low);
    CHECK(!source->decodeFrom(*source, {}));
    CHECK(!source->decodeFrom(*other, data));
    CHECK(!other->decodeFrom(*source, data));

    data = flat(g, {5}, 4.0F);
    auto& first = data.bins.front();
    ++first.coded;
    --data.bins[1].coded;
    CHECK(!source->decodeFrom(*source, data));
    --first.coded;
    ++data.bins[1].coded;
    first.erased = static_cast<std::uint16_t>(first.coded + 1);
    CHECK(!source->decodeFrom(*source, data));
    first.erased = first.coded;
    CHECK(!source->decodeFrom(*source, data));
    first.erased = 0;
    for (const float value : {-1.0F, 0.0F, std::numeric_limits<float>::infinity(),
                              std::numeric_limits<float>::quiet_NaN()}) {
        first.sinr = value;
        CHECK(!source->decodeFrom(*source, data));
    }
}

ULTRA_TEST(aSaturatedMeterReportsTheCurveLimit) {
    const auto& g = phy::kWideOfdm;
    const auto source = model(g, {13}, 1.0, 0.0);
    CHECK(source);
    if (!source) return;
    const auto data = flat(g, {13}, 100000.0F);
    const auto estimate = source->decodeFrom(*source, data);
    CHECK(estimate);
    if (!estimate) return;
    CHECK(estimate->snr.limit == phy::CurveLimit::High);
    CHECK(estimate->censored == 0);
}

ULTRA_TEST(theModelRequiresBothPowerPairsForEveryOfdmCarrier) {
    const auto& g = phy::kWideOfdm;
    const std::vector<double> p(g.carriers, 1.0);
    const std::vector<double> d(g.carriers, 0.0);
    const phy::OfdmPowers powers{p, d, p, d};
    auto uncalibrated = g;
    ++uncalibrated.cp_samples;
    CHECK(!OfdmRungModel::make(uncalibrated, {4}, powers));
    CHECK(!OfdmRungModel::make(g, {1}, powers));
    CHECK(!OfdmRungModel::make(g, kNoRung, powers));
    CHECK(!OfdmRungModel::make(g, {4}, {{}, d, p, d}));
    CHECK(!OfdmRungModel::make(g, {4}, {p, {}, p, d}));
    CHECK(!OfdmRungModel::make(g, {4}, {p, d, {}, d}));
    CHECK(!OfdmRungModel::make(g, {4}, {p, d, p, {}}));
    CHECK(!OfdmRungModel::make(g, {4}, {d, d, p, d}));
    CHECK(!OfdmRungModel::make(g, {4}, {p, d, d, d}));
    auto broken = p;
    for (const double bad : {-1.0, std::numeric_limits<double>::infinity(),
                             std::numeric_limits<double>::quiet_NaN()}) {
        broken.back() = bad;
        CHECK(!OfdmRungModel::make(g, {4}, {broken, d, p, d}));
        CHECK(!OfdmRungModel::make(g, {4}, {p, broken, p, d}));
        CHECK(!OfdmRungModel::make(g, {4}, {p, d, broken, d}));
        CHECK(!OfdmRungModel::make(g, {4}, {p, d, p, broken}));
    }
}

}  // namespace ultra::rate
