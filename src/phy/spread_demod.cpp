// The spread modem's demodulator (docs/design/phy.md, Spread robust modem): acquisition, the
// channel estimate, maximum-ratio combining of the paths with the estimate's own error in the
// soft bits, and the later passes on the decoder's soft output.

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "dsp/cholesky.hpp"
#include "phy/spread.hpp"
#include "phy/spread_frame.hpp"

namespace ultra::phy {

namespace {

// One air bit per group: hypothesis 0 sends +1 (bit 0), hypothesis 1 sends -1.
constexpr std::array<std::size_t, 2> kBitLabels{0, 1};
// tanh(15) is 1 in double: a soft symbol beyond this is certain.
constexpr double kCertainHalfLlr = 15.0;

// One slot's soft bit with the channel estimate's error: each path's gain is shrunk to its
// posterior mean beta g_hat (beta = P / (P + e)), its remaining variance v = P e / (P + e) joins
// the noise, so the paths' outputs y ~ CN(E R mu x, sigma_y^2 R + D + E^2 R V R), D the other
// paths' chips in each path's output, and the bit's log odds are 4 E Re{(C^-1 R mu)^H y}, exact
// for a Gaussian gain given its estimate. D is diagonal: the chips' parts in two paths' outputs
// are taken as uncorrelated.
double slotLlr(const spread::Track& track, std::size_t slot, double energy) {
    const std::size_t n = track.paths;
    std::array<double, kSpreadMaxPaths * kSpreadMaxPaths> c{};
    std::array<double, kSpreadMaxPaths> re{};
    std::array<double, kSpreadMaxPaths> im{};
    std::array<double, kSpreadMaxPaths> v{};
    std::array<std::complex<double>, kSpreadMaxPaths> mu{};
    for (std::size_t i = 0; i < n; ++i) {
        const double p = track.power[i];
        const double e = track.estimate_error[slot * n + i];
        const double beta = p + e > 0.0 ? p / (p + e) : 0.0;
        mu[i] = beta * std::complex<double>(track.estimate[slot * n + i]);
        v[i] = beta * e;
    }
    for (std::size_t i = 0; i < n; ++i) {
        std::complex<double> r_mu{};
        for (std::size_t j = 0; j < n; ++j) {
            r_mu += track.coupling[i * n + j] * mu[j];
            double rvr = 0.0;
            for (std::size_t l = 0; l < n; ++l)
                rvr += track.coupling[i * n + l] * v[l] * track.coupling[l * n + j];
            c[i * n + j] = track.thermal_noise * track.coupling[i * n + j] +
                           (i == j ? track.interference[i] : 0.0) + energy * energy * rvr;
        }
        re[i] = r_mu.real();
        im[i] = r_mu.imag();
    }
    std::array<double, kSpreadMaxPaths * kSpreadMaxPaths> c_copy = c;
    dsp::solveSpd(std::span(c).first(n * n), std::span(re).first(n));
    dsp::solveSpd(std::span(c_copy).first(n * n), std::span(im).first(n));
    double sum = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const std::complex<double> y(track.outputs[slot * n + i]);
        sum += re[i] * y.real() + im[i] * y.imag();
    }
    return 4.0 * energy * sum;
}

}  // namespace

struct SpreadDemodulator::State {
    spread::Code code;
    spread::Baseband frame;
    spread::Paths paths;
    spread::Track track;
    SpreadAcquisition acquisition;
    SoftSymbols symbols;
    bool read = false;

    void softBits(std::span<float> llrs);
    FrameQuality quality() const;
    void report();
};

void SpreadDemodulator::State::softBits(std::span<float> llrs) {
    for (std::size_t a = 0; a < code.data.size(); ++a) {
        const std::size_t slot = code.data[a];
        llrs[a] = frame.heard[slot] == 0 || track.paths == 0
                      ? 0.0F
                      : static_cast<float>(slotLlr(track, slot, code.reference_energy));
    }
    symbols.reset(kBitLabels, 1, llrs.size());
    for (std::size_t a = 0; a < llrs.size(); ++a) {
        symbols.metric[2 * a] = 0.5 * llrs[a];
        symbols.metric[2 * a + 1] = -0.5 * llrs[a];
    }
}

// On the robust symbol's scale (16-FSK's FFT bin over 1024 samples): the noise of a bin is 1024
// times one sample's, sigma_y^2 / E; the signal 1024^2 times a sample's power, E sum P / slot.
FrameQuality SpreadDemodulator::State::quality() const {
    const auto bin = static_cast<double>(kRobustSymbolSamples);
    const double energy = code.reference_energy;
    double power = 0.0;
    for (const double p : track.power)
        power += p;
    return {.noise_per_bin = bin * track.thermal_noise / energy,
            .signal_per_bin = bin * bin * energy * power / static_cast<double>(kSpreadSlotSamples),
            .residual_cfo_hz = paths.cfo_hz,
            .residual_estimate_hz = paths.cfo_hz};
}

void SpreadDemodulator::State::report() {
    acquisition = {.cfo_hz = paths.cfo_hz,
                   .drift_ppm = paths.drift * 1e6,
                   .paths = paths.delays_samples.size(),
                   .delays_samples = {},
                   .powers = {},
                   .doppler_sigma_hz = track.doppler_sigma_hz,
                   .significant = paths.significant};
    for (std::size_t i = 0; i < paths.delays_samples.size(); ++i) {
        acquisition.delays_samples[i] = static_cast<int>(std::lround(paths.delays_samples[i]));
        acquisition.powers[i] = track.power[i];
    }
}

SpreadDemodulator::SpreadDemodulator(std::size_t air_bits) : state_(std::make_unique<State>()) {
    state_->code = spread::makeCode(air_bits);
}

SpreadDemodulator::~SpreadDemodulator() = default;
SpreadDemodulator::SpreadDemodulator(SpreadDemodulator&&) noexcept = default;
SpreadDemodulator& SpreadDemodulator::operator=(SpreadDemodulator&&) noexcept = default;

FrameQuality SpreadDemodulator::demodulate(const SpreadRead& read,
                                           std::span<const dsp::Complex> analytic,
                                           std::span<float> llrs) {
    State& s = *state_;
    spread::mixFrame(analytic, read, spread::frameReach(read, s.code.slots), s.code.slots, s.frame);
    spread::acquire(s.code, s.frame, read, s.paths);
    spread::startTrack(s.code, s.frame, s.paths, s.track);
    spread::fitDoppler(s.code, s.track);
    spread::smooth(s.code, s.track);
    s.softBits(llrs);
    s.report();
    s.read = true;
    return s.quality();
}

bool SpreadDemodulator::reread(std::span<const float> air_posterior, std::span<float> llrs) {
    State& s = *state_;
    if (!s.read) return false;
    for (std::size_t a = 0; a < s.code.data.size(); ++a) {
        const std::size_t slot = s.code.data[a];
        // The extrinsic part: a slot's own reading never weighs its own observation.
        const double evidence = air_posterior[a] - llrs[a];
        const double half = std::clamp(0.5 * evidence, -kCertainHalfLlr, kCertainHalfLlr);
        s.track.soft[slot] = s.frame.heard[slot] != 0 ? std::tanh(half) : 0.0;
    }
    spread::smooth(s.code, s.track);
    s.softBits(llrs);
    s.report();
    return true;
}

double SpreadDemodulator::tailSamples(const SpreadRead& read) const {
    return spread::frameReach(read, state_->code.slots)[1];
}

const SpreadAcquisition& SpreadDemodulator::acquisition() const {
    return state_->acquisition;
}

const SoftSymbols& SpreadDemodulator::symbols() const {
    return state_->symbols;
}

}  // namespace ultra::phy
