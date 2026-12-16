#pragma once

// One valid frame shape. For isolated meter trials only the two training symbols arrive.
// Zero allowed CFO correction holds the observation grid fixed. The receiver still estimates
// and removes the rotation of the pair, and must report its primary meter even on refusal.

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "ofdm_air.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "rx/ofdm_frame_reader.hpp"

namespace ultra::rx::test {

struct MeterFrame {
    fec::Codec codec;
    phy::OfdmTables tables;
    phy::OfdmFrontEnd front;

    MeterFrame(const phy::OfdmGeometry& g, const Rung& rung, std::size_t cells)
        : codec(ofdmCode(rung, cells)),
          tables(phy::ofdmTables({.geometry = g,
                                  .modulation = rung.modulation,
                                  .pilot_spacing = phy::pilotSpacing(g, rung),
                                  .air_bits = codec.spec().air_bits})),
          front(g) {}

    OfdmDecision measure(std::span<const dsp::Complex> stream, double dial) {
        const auto stride = static_cast<double>(phy::symbolSamples(tables.shape.geometry));
        const OfdmOrigin origin{
            .first = 0., .stride = stride, .chirp_cfo_hz = dial, .phantom_bound_hz = 0.};
        const OfdmCandidate one{.tables = &tables, .codec = &codec};
        const auto refuse = [](std::span<const std::uint8_t>, const fec::CodeSpec&) {
            return false;
        };
        OfdmFrameReader reader(front, std::span(&one, 1), origin, refuse);
        return reader.finish(stream, 0);
    }
};

struct MeterPair {
    std::vector<std::complex<double>> a, b;

    double power() const {
        double sum = 0.;
        for (std::size_t i = 0; i < a.size(); ++i)
            sum += std::norm(a[i]) + std::norm(b[i]);
        return sum;
    }

    double difference(double phase) const {
        const std::complex<double> rotate = std::polar(1., -phase);
        double sum = 0.;
        for (std::size_t i = 0; i < a.size(); ++i)
            sum += std::norm(a[i] - b[i] * rotate);
        return sum / 2.;
    }

    double coherence() const {
        std::complex<double> z{};
        for (std::size_t i = 0; i < a.size(); ++i)
            z += b[i] * std::conj(a[i]);
        return 2. * std::abs(z) / power();
    }
};

struct MeterTrial {
    MeterPair pair;
    std::vector<dsp::Complex> stream;
};

inline double noiseRestoration(double k) {
    return 2. * k / (2. * k - 1.);
}

struct MeterReading {
    double ratio;
    double phase;
};

// Recover the measured difference energy D by conservation of energy. For pair
// energy P, sum |mean|^2 = (P-D)/2, and the receiver restores its noise to dD.
// Thus D/P = 1 / (1 + d(2 SNR + 1)). Compare amplitudes so a deep cancellation
// is well conditioned. At -inf a nonpositive signal gives a lower bound on D.
inline MeterReading verifyMeter(MeterFrame& frame, const MeterTrial& trial, double dial = 0.) {
    const auto& g = frame.tables.shape.geometry;
    const double stride = static_cast<double>(phy::symbolSamples(g));
    const auto d = frame.measure(trial.stream, dial);
    CHECK(!d.accepted && d.read_cfo_hz == dial);
    CHECK(std::isfinite(d.lts_residual_hz));
    const double phase = 2. * std::numbers::pi * d.lts_residual_hz * stride / kSampleRateHz;
    const double observed = std::sqrt(trial.pair.difference(phase) / trial.pair.power());
    const double ratio = powerRatioFromDb(d.carrier_snr_db);
    CHECK(std::isfinite(ratio));
    const double implied =
        1. / std::sqrt(1. + noiseRestoration(static_cast<double>(g.carriers)) * (2. * ratio + 1.));
    // Two transforms, then rotating and differencing float cells. Normalising a
    // length by the pair norm can double the sum of those amplitude errors.
    const double tolerance =
        2. * (2. * std::sqrt(phy::cellRounding(g)) + 2. * std::numeric_limits<float>::epsilon());
    if (std::isinf(d.carrier_snr_db))
        CHECK(observed >= implied - tolerance);
    else
        CHECK_NEAR(implied, observed, tolerance);
    return {ratio, phase};
}

}  // namespace ultra::rx::test
