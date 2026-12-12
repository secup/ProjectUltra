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

// Sums the energy of a band's bins over the blocks of silent gaps.
class GapReader {
   public:
    GapReader(std::span<const dsp::Complex> analytic, double low_hz, double high_hz)
        : analytic_(analytic),
          first_bin_(static_cast<std::size_t>(std::max(1.0, std::ceil(low_hz / kBinHz)))),
          last_bin_(static_cast<std::size_t>(std::floor(high_hz / kBinHz))) {}

    // The blocks within [start, end) that the span holds.
    void add(long long start, long long end) {
        const auto length = static_cast<long long>(kBlockSamples);
        for (long long at = start; at + length <= end; at += length) {
            if (at < 0 || static_cast<std::size_t>(at) + kBlockSamples > analytic_.size()) continue;
            std::copy_n(analytic_.begin() + at, kBlockSamples, block_.begin());
            fft_.forward(block_);
            for (std::size_t bin = first_bin_; bin <= last_bin_; ++bin) {
                energy_ += std::norm(std::complex<double>(block_[bin]));
                ++bins_;
            }
        }
    }

    // The mean energy of a bin, 0 when no block was read.
    double binEnergy() const { return bins_ > 0 ? energy_ / static_cast<double>(bins_) : 0.0; }

   private:
    static constexpr double kBinHz = kSampleRateHz / static_cast<double>(kBlockSamples);
    std::span<const dsp::Complex> analytic_;
    std::size_t first_bin_;
    std::size_t last_bin_;
    dsp::Fft fft_{kBlockSamples};
    std::vector<dsp::Complex> block_ = std::vector<dsp::Complex>(kBlockSamples);
    double energy_ = 0.0;
    std::size_t bins_ = 0;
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

double chirpGapNoise(std::span<const dsp::Complex> analytic, double up_start, double cfo_hz,
                     const ChirpGeometry& geometry) {
    const long long first = std::llround(up_start);
    const auto spacing = static_cast<long long>(sweepSpacingSamples(geometry));
    const auto sweep = static_cast<long long>(sweepSamples(geometry));
    const auto guard = static_cast<long long>(kGapGuardSamples);
    GapReader reader(analytic, geometry.low_hz + cfo_hz, geometry.high_hz + cfo_hz);
    for (const long long gap : {first + sweep, first + spacing + sweep})
        reader.add(gap + guard, gap + spacing - sweep - guard);
    return reader.binEnergy() / static_cast<double>(kBlockSamples);
}

}  // namespace ultra::sync
