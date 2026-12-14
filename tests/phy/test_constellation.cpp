#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <numbers>
#include <vector>

#include "check.hpp"
#include "phy/constellation.hpp"
#include "phy/soft_bits.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

constexpr std::array<Modulation, 5> kCoherent = {
    Modulation::Qpsk, Modulation::Psk8, Modulation::Qam16, Modulation::Qam32, Modulation::Qam64};

double fromDb(double db) {
    return std::pow(10.0, db / 10.0);
}

double gaussianTail(double x) {
    return 0.5 * std::erfc(x / std::numbers::sqrt2);
}

// The SNR at which each constellation's nearest-point bit errors are near 2 % (Es/N0, dB).
double testSnrDb(Modulation modulation) {
    switch (modulation) {
        case Modulation::Qpsk:
            return 6.0;
        case Modulation::Psk8:
            return 11.0;
        case Modulation::Qam16:
            return 13.0;
        case Modulation::Qam32:
            return 16.0;
        default:
            return 19.0;
    }
}

std::size_t nearest(const Constellation& constellation, dsp::Complex y) {
    std::size_t best = 0;
    for (std::size_t label = 1; label < constellation.points.size(); ++label)
        if (std::norm(y - constellation.points[label]) < std::norm(y - constellation.points[best]))
            best = label;
    return best;
}

// Exact nearest-point bit errors of one Gray axis of `levels` odd-spaced levels at `unit`
// (amplitude per level step / 2) in real noise of deviation sigma: per level and bit, the
// probability of landing in a level whose label differs in that bit, summed over the bits.
double axisBitErrors(std::size_t levels, double unit, double sigma) {
    double errors = 0.0;
    const auto at = [&](std::size_t l) {
        return unit * (2.0 * static_cast<double>(l) - static_cast<double>(levels - 1));
    };
    for (std::size_t sent = 0; sent < levels; ++sent) {
        for (std::size_t got = 0; got < levels; ++got) {
            const double low = got == 0 ? -1e300 : at(got) - unit;
            const double high = got + 1 == levels ? 1e300 : at(got) + unit;
            const double p =
                gaussianTail((low - at(sent)) / sigma) - gaussianTail((high - at(sent)) / sigma);
            errors += p * std::popcount((sent ^ (sent >> 1)) ^ (got ^ (got >> 1)));
        }
    }
    return errors / static_cast<double>(levels);
}

// Exact nearest-point bit error rate of the Gray QAM at `snr`.
double qamTheory(std::size_t bits, double snr) {
    const std::size_t bits_i = (bits + 1) / 2;
    const std::size_t levels_i = std::size_t{1} << bits_i;
    const std::size_t levels_q = std::size_t{1} << (bits - bits_i);
    const auto power = [](std::size_t l) { return (static_cast<double>(l * l) - 1.0) / 3.0; };
    const double unit = 1.0 / std::sqrt(power(levels_i) + power(levels_q));
    const double sigma = std::sqrt(0.5 / snr);
    return (axisBitErrors(levels_i, unit, sigma) + axisBitErrors(levels_q, unit, sigma)) /
           static_cast<double>(bits);
}

// Exact nearest-point bit error rate of Gray 8PSK at Es/N0 `snr`, from the received phase's density
// about the sent point, p(t) = e^(-g sin^2 t) (e^(-a^2 / 2) + a sqrt(2 pi) Phi(a)) / (2 pi),
// a = sqrt(2 g) cos t, integrated over each decision sector.
double pskTheory(double snr) {
    constexpr std::size_t kPoints = 8;
    constexpr int kSteps = 4000;  // per sector: the density is smooth, so this is exact to 1e-9
    const double sector = 2.0 * std::numbers::pi / kPoints;
    std::array<double, kPoints> land{};
    for (std::size_t k = 0; k < kPoints; ++k) {
        for (int step = 0; step < kSteps; ++step) {
            const double t =
                static_cast<double>(k) * sector - sector / 2.0 + (step + 0.5) * sector / kSteps;
            const double a = std::sqrt(2.0 * snr) * std::cos(t);
            const double density = std::exp(-snr * std::sin(t) * std::sin(t)) *
                                   (std::exp(-a * a / 2.0) + a * std::sqrt(2.0 * std::numbers::pi) *
                                                                 (1.0 - gaussianTail(a))) /
                                   (2.0 * std::numbers::pi);
            land.at(k) += density * sector / kSteps;
        }
    }
    double errors = 0.0;
    for (std::size_t p = 0; p < kPoints; ++p)
        for (std::size_t k = 0; k < kPoints; ++k)
            errors += land.at(k) * std::popcount((p ^ (p >> 1)) ^ (((p + k) % kPoints) ^
                                                                   (((p + k) % kPoints) >> 1)));
    return errors / (kPoints * 3.0);
}

struct Reception {
    std::size_t label;
    dsp::Complex y;
};

Reception receive(const Constellation& constellation, double snr, sim::Random& random) {
    const auto label = static_cast<std::size_t>(random.uniform() *
                                                static_cast<double>(constellation.points.size()));
    const std::complex<double> noise = random.complexGaussian() / std::sqrt(snr);
    const dsp::Complex y =
        constellation.points[label] +
        dsp::Complex{static_cast<float>(noise.real()), static_cast<float>(noise.imag())};
    return {label, y};
}

}  // namespace

ULTRA_TEST(everyConstellationHasUnitPowerAndGrayNeighbours) {
    for (const Modulation modulation : kCoherent) {
        const Constellation c = constellationOf(modulation);
        CHECK(c.points.size() == (std::size_t{1} << c.bits));
        double power = 0.0;
        for (const dsp::Complex s : c.points)
            power += std::norm(s);
        CHECK_NEAR(power / static_cast<double>(c.points.size()), 1.0, 1e-6);
        for (std::size_t a = 0; a < c.points.size(); ++a) {
            double closest = std::numeric_limits<double>::infinity();
            for (std::size_t b = 0; b < c.points.size(); ++b)
                if (b != a)
                    closest = std::min(closest, double{std::norm(c.points[a] - c.points[b])});
            for (std::size_t b = 0; b < c.points.size(); ++b)
                if (b != a && std::norm(c.points[a] - c.points[b]) < closest * 1.0001)
                    CHECK(std::popcount(a ^ b) == 1);
        }
    }
}

// Nearest-point decisions at about 2 % bit errors, 40,000 symbols each, against the exact rate;
// the bound is four standard errors counting a symbol's bits as one draw (the most correlated
// they can be).
ULTRA_TEST(nearestPointBitErrorsMeetTheExactRateOnAwgn) {
    for (const Modulation modulation : kCoherent) {
        const Constellation c = constellationOf(modulation);
        const double snr = fromDb(testSnrDb(modulation));
        const double theory =
            modulation == Modulation::Psk8 ? pskTheory(snr) : qamTheory(c.bits, snr);
        sim::Random random(17 + static_cast<std::uint64_t>(modulation));
        constexpr std::size_t kSymbols = 40000;
        std::size_t errors = 0;
        for (std::size_t n = 0; n < kSymbols; ++n) {
            const Reception r = receive(c, snr, random);
            errors += static_cast<std::size_t>(std::popcount(r.label ^ nearest(c, r.y)));
        }
        const double measured =
            static_cast<double>(errors) / static_cast<double>(kSymbols * c.bits);
        const double standard_error =
            std::sqrt(theory * (1.0 - theory) * static_cast<double>(c.bits) /
                      static_cast<double>(kSymbols * c.bits));
        CHECK(theory > 0.005 && theory < 0.05);
        CHECK(std::abs(measured - theory) < 4.0 * standard_error);
    }
}

namespace {

// The soft bits' own error probability, 1 / (1 + e^|L|), and their hard decisions' errors, summed
// over every bit (set 0) and over the bits with 1 < |L| < 3 (set 1).
struct Calibration {
    std::array<double, 2> predicted{};
    std::array<double, 2> wrong{};
    std::array<double, 2> count{};
};

Calibration calibrationOf(const Constellation& c, double snr, sim::Random& random) {
    std::vector<double> metric(c.points.size());
    std::vector<float> llrs(c.bits);
    Calibration sums;
    for (std::size_t n = 0; n < 20000; ++n) {
        const Reception r = receive(c, snr, random);
        cellLlrs(c, {.z = r.y * static_cast<float>(snr), .g = static_cast<float>(snr)}, metric,
                 llrs);
        for (std::size_t bit = 0; bit < c.bits; ++bit) {
            const int sent = static_cast<int>((r.label >> (c.bits - 1 - bit)) & 1U);
            const double magnitude = std::abs(static_cast<double>(llrs[bit]));
            const double error = (llrs[bit] < 0.0F ? 1 : 0) != sent ? 1.0 : 0.0;
            for (std::size_t set = 0; set < 2; ++set) {
                if (set == 1 && (magnitude < 1.0 || magnitude > 3.0)) continue;
                sums.predicted.at(set) += 1.0 / (1.0 + std::exp(magnitude));
                sums.wrong.at(set) += error;
                sums.count.at(set) += 1.0;
            }
        }
    }
    return sums;
}

}  // namespace

// The soft bits' predicted error rate equals their measured one (four standard errors), over every
// bit and over the bits with 1 < |L| < 3.
ULTRA_TEST(softBitsPredictTheirOwnErrorRate) {
    for (const Modulation modulation : kCoherent) {
        const Constellation c = constellationOf(modulation);
        sim::Random random(91 + static_cast<std::uint64_t>(modulation));
        const Calibration sums = calibrationOf(c, fromDb(testSnrDb(modulation) - 3.0), random);
        for (std::size_t set = 0; set < 2; ++set) {
            const double p = sums.predicted.at(set) / sums.count.at(set);
            const double standard_error =
                std::sqrt(p * (1.0 - p) * static_cast<double>(c.bits) / sums.count.at(set));
            CHECK(sums.count.at(set) > 1000.0);
            CHECK(std::abs(sums.wrong.at(set) / sums.count.at(set) - p) < 4.0 * standard_error);
        }
    }
}

// Two receptions of one cell through different channels and noises: their statistics added give
// the LLRs of the two likelihoods multiplied, exactly.
ULTRA_TEST(receptionsCombineByAddingTheirStatistics) {
    const Constellation c = constellationOf(Modulation::Qam16);
    sim::Random random(5);
    std::vector<double> metric(c.points.size());
    std::vector<double> joint(c.points.size());
    std::vector<float> added(c.bits);
    std::vector<float> direct(c.bits);
    for (int trial = 0; trial < 200; ++trial) {
        const auto label = static_cast<std::size_t>(trial) % c.points.size();
        CellStatistic sum;
        std::fill(joint.begin(), joint.end(), 0.0);
        for (int copy = 0; copy < 2; ++copy) {
            const std::complex<double> h = random.complexGaussian();
            const double v = 0.05 + random.uniform();
            const std::complex<double> y =
                h * std::complex<double>(c.points[label]) + random.complexGaussian() * std::sqrt(v);
            sum.z += dsp::Complex(std::conj(h) * y / v);
            sum.g += static_cast<float>(std::norm(h) / v);
            for (std::size_t s = 0; s < c.points.size(); ++s)
                joint[s] -= std::norm(y - h * std::complex<double>(c.points[s])) / v;
        }
        cellLlrs(c, sum, metric, added);
        marginalise(joint, c.labels, direct);
        for (std::size_t bit = 0; bit < c.bits; ++bit)
            CHECK_NEAR(added[bit], direct[bit], 1e-3 * (1.0 + std::abs(direct[bit])));
    }
}

// The information is near 0 far below the noise and near the bits far above it, never falls as
// the SNR rises, and matches a Monte Carlo estimate from the exact soft bits (each bit carries
// 1 - log2(1 + e^(-L)) of the sent bit's sign) within four standard errors.
ULTRA_TEST(bicmInformationHasItsLimitsAndMatchesMonteCarlo) {
    for (const Modulation modulation : kCoherent) {
        const Constellation c = constellationOf(modulation);
        const auto bits = static_cast<double>(c.bits);
        CHECK(bicmInformation(c, fromDb(-30.0)) < 0.01);
        CHECK(bicmInformation(c, fromDb(40.0)) > bits - 0.001);
        double previous = 0.0;
        for (int db = -10; db <= 30; db += 5) {
            const double information = bicmInformation(c, fromDb(db));
            CHECK(information >= previous - 1e-9);
            previous = information;
        }
        const double snr = fromDb(testSnrDb(modulation) - 6.0);
        sim::Random random(300 + static_cast<std::uint64_t>(modulation));
        std::vector<double> metric(c.points.size());
        std::vector<float> llrs(c.bits);
        double sum = 0.0;
        double squares = 0.0;
        constexpr int kSamples = 20000;
        for (int n = 0; n < kSamples; ++n) {
            const Reception r = receive(c, snr, random);
            cellLlrs(c, {.z = r.y * static_cast<float>(snr), .g = static_cast<float>(snr)}, metric,
                     llrs);
            double information = 0.0;
            for (std::size_t bit = 0; bit < c.bits; ++bit) {
                const double sign = ((r.label >> (c.bits - 1 - bit)) & 1U) != 0 ? -1.0 : 1.0;
                information += 1.0 - std::log2(1.0 + std::exp(-sign * llrs[bit]));
            }
            sum += information;
            squares += information * information;
        }
        const double mean = sum / kSamples;
        const double standard_error = std::sqrt((squares / kSamples - mean * mean) / kSamples);
        CHECK(std::abs(bicmInformation(c, snr) - mean) < 4.0 * standard_error + 1e-4);
    }
}

// Each path of bicmInformation against the plane's integral at kQuadratureOrder: a product
// constellation's axes (QPSK, 16QAM, 32QAM's 8 x 4 with its unequal axes, 64QAM) to 1e-6 bits,
// 8PSK's plane at kPlaneQuadratureOrder to 1e-4 bits, every 2.5 dB from -10 to 40 (the products'
// reference costs up to 0.35 s a point, so they are read every 12.5 dB).
ULTRA_TEST(bicmInformationMatchesThePlaneOnEachPath) {
    for (const Modulation modulation : kCoherent) {
        const Constellation c = constellationOf(modulation);
        const bool product = modulation != Modulation::Psk8;
        const double step = product ? 12.5 : 2.5;
        const auto points = static_cast<int>(std::lround(50.0 / step));
        for (int i = 0; i <= points; ++i) {
            const double db = -10.0 + step * i;
            const double reference = bicmInformationOverPlane(c, fromDb(db), kQuadratureOrder);
            CHECK_NEAR(bicmInformation(c, fromDb(db)), reference, product ? 1e-6 : 1e-4);
        }
    }
}

// The path follows the constellation's structure, not its modulation: 16QAM turned by 10 degrees
// is no product, so it is integrated over the plane; the same points unturned take the axes.
ULTRA_TEST(bicmInformationDispatchesOnStructure) {
    Constellation turned = constellationOf(Modulation::Qam16);
    const dsp::Complex turn = std::polar(1.0F, 10.0F * std::numbers::pi_v<float> / 180.0F);
    for (dsp::Complex& point : turned.points)
        point *= turn;
    const double snr = fromDb(12.0);
    CHECK(bicmInformation(turned, snr) ==
          bicmInformationOverPlane(turned, snr, kPlaneQuadratureOrder));
    const Constellation square = constellationOf(Modulation::Qam16);
    CHECK(bicmInformation(square, snr) !=
          bicmInformationOverPlane(square, snr, kPlaneQuadratureOrder));
}

}  // namespace ultra::phy
