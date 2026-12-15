#include <array>
#include <cmath>
#include <limits>

#include "base/units.hpp"
#include "check.hpp"
#include "phy/information_curve.hpp"

namespace ultra::phy {

namespace {

constexpr std::array<Modulation, 5> kCoherent = {
    Modulation::Qpsk, Modulation::Psk8, Modulation::Qam16, Modulation::Qam32, Modulation::Qam64};

// The inverse returns dB. Evaluate the resulting information through the
// public linear-SNR API, including the log and exponential round trip.
void roundTrip(const InformationCurve& curve, double information) {
    const auto snr = curve.inverse(information);
    CHECK(snr.limit == CurveLimit::None);
    const double recovered = curve.at(powerRatioFromDb(snr.db));
    CHECK(std::abs(recovered - information) <= 32.0 * std::numeric_limits<double>::epsilon());
}

}  // namespace

ULTRA_TEST(informationInvertsAcrossEveryRisingInterval) {
    for (const auto modulation : kCoherent) {
        const InformationCurve curve(modulation);
        const auto low = curve.inverse(0.0);
        const auto high = curve.inverse(1.0);
        CHECK(low.limit == CurveLimit::Low && low.db == -20.0);
        CHECK(high.limit == CurveLimit::High && high.db > low.db && high.db <= 45.0);
        CHECK(curve.at(powerRatioFromDb(high.db)) >= 1.0 - 1e-12);
        double prior = curve.at(powerRatioFromDb(low.db));
        for (int step = 1; low.db + step <= high.db; ++step) {
            const double db = low.db + step;
            const double next = curve.at(powerRatioFromDb(db));
            CHECK(next >= prior);
            for (int part = 1; part < 8; ++part) {
                const double information = prior + (next - prior) * (part / 8.0);
                if (prior < information && information < next && information < 1.0)
                    roundTrip(curve, information);
            }
            if (db < high.db && next < 1.0) roundTrip(curve, next);
            prior = next;
        }
    }
}

ULTRA_TEST(theCurveBoundsDoNotMasqueradeAsMeasurements) {
    constexpr double kInf = std::numeric_limits<double>::infinity();
    constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
    for (const auto modulation : kCoherent) {
        const InformationCurve curve(modulation);
        CHECK(curve.at(0.0) == 0.0);
        CHECK(curve.at(-1.0) == 0.0);
        CHECK(std::isnan(curve.at(kNan)));
        CHECK(curve.inverse(curve.at(powerRatioFromDb(-30.0))).limit == CurveLimit::Low);
        CHECK(curve.inverse(curve.at(kInf)).limit == CurveLimit::High);
        CHECK(curve.inverse(-0.01).limit == CurveLimit::Low);
        CHECK(curve.inverse(std::nextafter(1.0, 2.0)).limit == CurveLimit::High);
        for (const double bad : {-kInf, kInf, kNan}) {
            const auto result = curve.inverse(bad);
            CHECK(result.limit == CurveLimit::Invalid && std::isnan(result.db));
        }
    }
}

}  // namespace ultra::phy
