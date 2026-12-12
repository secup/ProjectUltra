#include "sync/chirp_level.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <vector>

#include "base/units.hpp"

namespace ultra::sync {

namespace {

// 21 ms: a projection this short loses nothing to 1 Hz Doppler, and the 10 Hz offset a chirp
// shows on a path 2 ms late costs it 6 % of that path's power.
constexpr std::size_t kBlockSamples = 1024;

// Sums each block's projection of the received chirp on its known waveform.
struct Projector {
    std::span<const dsp::Complex> analytic;
    double cfo_hz;
    double noise_per_sample;
    double signal = 0.0;     // sum over blocks of |<x, t>|^2 - noise * |t|^2
    double template2 = 0.0;  // sum over blocks of (|t|^2)^2

    // One sweep, its first sample at `start` in the span; blocks the span does not hold are left
    // out.
    void add(std::span<const dsp::Complex> sweep, long long start) {
        for (std::size_t block = 0; block + kBlockSamples <= sweep.size(); block += kBlockSamples) {
            const long long first = start + static_cast<long long>(block);
            if (first < 0 || static_cast<std::size_t>(first) + kBlockSamples > analytic.size())
                continue;
            std::complex<double> inner{};
            double energy = 0.0;
            for (std::size_t n = block; n < block + kBlockSamples; ++n) {
                const double phase =
                    -2.0 * std::numbers::pi * cfo_hz * static_cast<double>(n) / kSampleRateHz;
                const std::complex<double> t(sweep[n]);
                const std::complex<double> x(analytic[static_cast<std::size_t>(start) + n]);
                inner += x * std::polar(1.0, phase) * std::conj(t);
                energy += std::norm(t);
            }
            signal += std::norm(inner) - noise_per_sample * energy;
            template2 += energy * energy;
        }
    }
};

}  // namespace

double chirpPower(std::span<const dsp::Complex> analytic, double up_start, double cfo_hz,
                  const ChirpGeometry& geometry, double noise_per_sample) {
    Projector projector{
        .analytic = analytic, .cfo_hz = cfo_hz, .noise_per_sample = noise_per_sample};
    const long long first = std::llround(up_start);
    projector.add(chirpSweep(geometry, true), first);
    projector.add(chirpSweep(geometry, false),
                  first + static_cast<long long>(sweepSpacingSamples(geometry)));
    if (projector.template2 <= 0.0) return 0.0;
    return std::max(0.0, projector.signal / projector.template2);
}

}  // namespace ultra::sync
