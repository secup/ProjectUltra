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
                                  .pilot_spacing = phy::pilotSpacing(g),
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

    // The LTS meter recomputed from the pair as the reader saw it at the rotation `phase`
    // (phy::ltsCarrierSnrDb): each carrier's noise as the receiver reads it, noisePerCarrier of
    // the difference with its degree of freedom restored (`restore`), and the band's signal
    // squared from the pair's correlation, |Z|^2 - 2 sum N_c power_c + sum N_c^2.
    struct Meter {
        double signal_squared = 0.;
        double noise = 0.;  // sum N_c
    };
    Meter meter(double phase, double restore) const {
        const std::complex<double> rotate = std::polar(1., -phase);
        phy::LtsReading reading;
        reading.heard = true;
        std::complex<double> z{};
        for (std::size_t i = 0; i < a.size(); ++i) {
            reading.difference.push_back(restore * std::norm(a[i] - b[i] * rotate) / 2.);
            z += b[i] * std::conj(a[i]);
        }
        const std::vector<double> noise = phy::noisePerCarrier(reading);
        Meter out{.signal_squared = std::norm(z)};
        for (std::size_t i = 0; i < noise.size(); ++i) {
            const double power = (std::norm(a[i]) + std::norm(b[i])) / 2.;
            out.signal_squared += noise[i] * noise[i] - 2. * noise[i] * power;
            out.noise += noise[i];
        }
        return out;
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

// The reader's meter against MeterPair::meter at the reported rotation, both in the band's signal
// squared over the pair's power squared ((P / 2)^2), where a near-cancellation stays well
// conditioned. At -inf the recomputed signal squared is at most the tolerance.
inline MeterReading verifyMeter(MeterFrame& frame, const MeterTrial& trial, double dial = 0.) {
    const auto& g = frame.tables.shape.geometry;
    const double stride = static_cast<double>(phy::symbolSamples(g));
    const auto d = frame.measure(trial.stream, dial);
    CHECK(!d.accepted && d.read_cfo_hz == dial);
    CHECK(std::isfinite(d.lts_residual_hz));
    const double phase = 2. * std::numbers::pi * d.lts_residual_hz * stride / kSampleRateHz;
    const MeterPair::Meter expected =
        trial.pair.meter(phase, noiseRestoration(static_cast<double>(g.carriers)));
    const double ratio = powerRatioFromDb(d.carrier_snr_db);
    CHECK(std::isfinite(ratio));
    const double scale = std::pow(trial.pair.power() / 2., 2);
    const double read = std::pow(ratio * expected.noise, 2) / scale;
    // Two transforms of float cells: each of the three terms (each at most the scale) carries a
    // relative error of a few times the cells' rounding.
    const double tolerance =
        8. * (std::sqrt(phy::cellRounding(g)) + std::numeric_limits<float>::epsilon());
    if (std::isinf(d.carrier_snr_db))
        CHECK(expected.signal_squared / scale <= tolerance);
    else
        CHECK_NEAR(read, expected.signal_squared / scale, tolerance);
    return {ratio, phase};
}

}  // namespace ultra::rx::test
