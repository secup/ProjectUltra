// The spread modem's channel tracking (docs/design/phy.md, Spread robust modem): every slot's raw
// path gains by joint least squares, a Gaussian kernel smoother over the slots (leave-one-out, so
// a slot's own reading never enters its estimate), its width from the Doppler, and the estimate's
// error variance for the soft bits.

#include <algorithm>
#include <bit>
#include <cassert>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <span>

#include "phy/spread_frame.hpp"

namespace ultra::phy::spread {

namespace {

// The cross-validated widths: from the pilot spacing (a narrower kernel reaches no other pilot)
// to the frame, a fourth of an octave apart. Near its optimum the error is a w^4 bias plus a 1/w
// noise; half a step (2^(1/8)) off costs (2^(1/2) + 4 x 2^(-1/8)) / 5 = 1.017 of it, 0.07 dB.
constexpr double kWidthRatio = 1.189207115002721;  // 2^(1/4)
// The Doppler read back from a width, 40 steps a decade (half a step: 0.125 dB of sigma_f). From a
// channel at rest for a frame (1 mHz turns a gain 0.06 rad in 10.24 s) to the widest spectrum the
// pilots sample unaliased: +-4 sigma_f (all but 6e-5 of its power) inside their +-15.6 Hz
// (31.25 pilots a second), 3.9 Hz, wideband; 2.9 Hz at 500 Hz.
constexpr double kLowestSigmaHz = 1e-3;
double highestSigmaHz(const Code& code) {
    return 1.0 / (2.0 * code.geometry.pilotSeconds()) / 4.0;
}
constexpr double kSigmaRatio = 1.0592537251772889;  // 10^(1/40)

// The points of the geometric grid first x ratio^k from first to last.
std::size_t gridPoints(double first, double last, double ratio) {
    return static_cast<std::size_t>(std::log(last / first) / std::log(ratio)) + 1;
}

double frameSeconds(const Code& code) {
    return static_cast<double>(code.slots) * code.geometry.slotSeconds();
}

// The squared error a Gaussian kernel of std width_s leaves on a Gaussian Doppler spectrum of std
// sigma_hz and power `power`: P (1 - 2 E[H] + E[H^2]), H(f) = exp(-2 pi^2 width^2 f^2).
double smoothingBias(double width_s, double sigma_hz, double power) {
    const double a =
        4.0 * std::numbers::pi * std::numbers::pi * width_s * width_s * sigma_hz * sigma_hz;
    return power * (1.0 - 2.0 / std::sqrt(1.0 + a) + 1.0 / std::sqrt(1.0 + 2.0 * a));
}

// The width minimising bias + noise / (rate 2 sqrt(pi) width), the kernel's effective count of
// observations at rate_hz, on a grid from a slot to four frames: there the kernel weighs the
// frame's far end exp(-1/32) = 0.97 of its near end, a plain mean (a channel at rest).
double optimalWidth(const Code& code, double sigma_hz, double power, double noise, double rate_hz) {
    double best = code.geometry.slotSeconds();
    double best_error = std::numeric_limits<double>::infinity();
    const std::size_t points =
        gridPoints(code.geometry.slotSeconds(), 4.0 * frameSeconds(code), kSigmaRatio);
    for (std::size_t k = 0; k < points; ++k) {
        const double width_s =
            code.geometry.slotSeconds() * std::pow(kSigmaRatio, static_cast<double>(k));
        const double count = std::max(1.0, rate_hz * 2.0 * std::sqrt(std::numbers::pi) * width_s);
        const double error = smoothingBias(width_s, sigma_hz, power) + noise / count;
        if (error < best_error) {
            best_error = error;
            best = width_s;
        }
    }
    return best;
}

// The kernel's and its square's spectra on the FFT's circle (lags past the frame are zero).
void kernelSpectra(const Code& code, double width_s, Track& track) {
    const std::size_t length = track.fft->length();
    track.kernel.assign(length, dsp::Complex{});
    track.kernel_squared.assign(length, dsp::Complex{});
    for (std::size_t n = 0; n < length; ++n) {
        const double lag = n < length / 2 ? static_cast<double>(n)
                                          : static_cast<double>(n) - static_cast<double>(length);
        if (std::abs(lag) >= static_cast<double>(code.slots)) continue;
        const double t = lag * code.geometry.slotSeconds();
        const double w = std::exp(-t * t / (2.0 * width_s * width_s));
        track.kernel[n] = static_cast<float>(w);
        track.kernel_squared[n] = static_cast<float>(w * w);
    }
    track.fft->forward(track.kernel);
    track.fft->forward(track.kernel_squared);
}

// The spectrum of a per-slot sequence, zero-padded.
void spectrumOf(std::span<const dsp::Complex> values, Track& track,
                std::vector<dsp::Complex>& out) {
    out.assign(track.fft->length(), dsp::Complex{});
    std::ranges::copy(values, out.begin());
    track.fft->forward(out);
}

// The slots' sums under a kernel: inverse FFT of the product, the first `slots` lags.
void convolve(std::span<const dsp::Complex> spectrum, std::span<const dsp::Complex> kernel,
              Track& track, std::vector<dsp::Complex>& out) {
    out.resize(spectrum.size());
    for (std::size_t n = 0; n < spectrum.size(); ++n)
        out[n] = spectrum[n] * kernel[n];
    track.fft->inverse(out);
}

// The soft symbols' squares (the observations' weights) under the kernel and its square.
void weightSums(const Code& code, Track& track) {
    std::vector<dsp::Complex> squares(code.slots);
    for (std::size_t k = 0; k < code.slots; ++k)
        squares[k] = static_cast<float>(track.soft[k] * track.soft[k]);
    spectrumOf(squares, track, track.weights);
    convolve(track.weights, track.kernel, track, track.sums);
    convolve(track.weights, track.kernel_squared, track, track.spreads);
}

// The float FFT's round-off on a convolved sum, relative to the whole sequence's: its epsilon per
// stage, log2 of its length stages.
double roundOff(const Track& track, double total) {
    return std::numeric_limits<float>::epsilon() *
           std::log2(static_cast<double>(track.fft->length())) * total;
}

// One path's estimate at every slot from the other slots (leave-one-out), and its noise. A slot
// whose evidence from the others is under the convolution's round-off is unseen.
void estimatePath(const Code& code, std::size_t path, Track& track) {
    std::vector<dsp::Complex> observations(code.slots);
    double total = 0.0;
    for (std::size_t k = 0; k < code.slots; ++k) {
        observations[k] = track.raw[k * track.paths + path] * static_cast<float>(track.soft[k]);
        total += track.soft[k] * track.soft[k];
    }
    std::vector<dsp::Complex> spectrum;
    spectrumOf(observations, track, spectrum);
    convolve(spectrum, track.kernel, track, track.work);
    const double floor = roundOff(track, total);
    for (std::size_t k = 0; k < code.slots; ++k) {
        const double weight = track.soft[k] * track.soft[k];  // the kernel is 1 at lag 0
        const double sum = static_cast<double>(track.sums[k].real()) - weight;
        const double spread = static_cast<double>(track.spreads[k].real()) - weight;
        const std::size_t at = k * track.paths + path;
        const bool seen = sum > floor;
        track.estimate[at] =
            seen ? (track.work[k] - observations[k]) / static_cast<float>(sum) : dsp::Complex{};
        track.estimate_error[at] =
            seen ? track.raw_noise[path] * spread / (sum * sum) : track.power[path];
    }
}

// The leave-one-out error of one path's estimate at its observations (weights from the soft
// symbols): |m z - m^2 g_hat|^2, a pilot's |z - g_hat|^2. A slot no other observation reaches is
// predicted as nothing, its whole reading the error.
double heldOutError(const Code& code, std::size_t path, const Track& track) {
    double error = 0.0;
    for (std::size_t k = 0; k < code.slots; ++k) {
        const double weight = track.soft[k] * track.soft[k];
        if (weight == 0.0) continue;
        const std::size_t at = k * track.paths + path;
        const dsp::Complex observed = track.raw[at] * static_cast<float>(track.soft[k]);
        error += std::norm(observed - track.estimate[at] * static_cast<float>(weight));
    }
    return error;
}

// The width whose held-out error over every path is least.
double crossValidatedWidth(const Code& code, Track& track) {
    double best = code.geometry.pilotSeconds();
    double best_error = std::numeric_limits<double>::infinity();
    const std::size_t points =
        gridPoints(code.geometry.pilotSeconds(), frameSeconds(code), kWidthRatio);
    for (std::size_t k = 0; k < points; ++k) {
        const double width_s =
            code.geometry.pilotSeconds() * std::pow(kWidthRatio, static_cast<double>(k));
        kernelSpectra(code, width_s, track);
        weightSums(code, track);
        double error = 0.0;
        for (std::size_t path = 0; path < track.paths; ++path) {
            estimatePath(code, path, track);
            error += heldOutError(code, path, track);
        }
        if (error < best_error) {
            best_error = error;
            best = width_s;
        }
    }
    return best;
}

double observationRate(const Code& code, const Track& track) {
    double sum = 0.0;
    for (const double m : track.soft)
        sum += m * m;
    return sum / frameSeconds(code);
}

std::size_t fftLengthFor(std::size_t slots) {
    return std::bit_ceil(2 * slots);
}

// Every slot's path outputs de-rotated by the residual CFO, and their least-squares gains.
void readSlots(const Code& code, const Baseband& frame, const Paths& paths, Track& track) {
    // The search keeps only sets that resolve (findPaths): a subset of one resolves too.
    [[maybe_unused]] const bool resolved =
        resolvePaths(code.geometry, paths.delays_samples, track.inverse);
    assert(resolved);
    const std::size_t n = track.paths;
    const double energy = code.reference_energy;
    for (std::size_t k = 0; k < code.slots; ++k) {
        if (frame.heard[k] == 0) continue;
        const double phase =
            -2.0 * std::numbers::pi * paths.cfo_hz * slotSeconds(code, frame, k, paths.drift);
        const dsp::Complex turn(static_cast<float>(std::cos(phase)),
                                static_cast<float>(std::sin(phase)));
        for (std::size_t i = 0; i < n; ++i)
            track.outputs[k * n + i] =
                correlate(code, frame, k, paths.delays_samples[i], paths.drift) * turn;
        for (std::size_t i = 0; i < n; ++i) {
            dsp::Complex sum{};
            for (std::size_t j = 0; j < n; ++j)
                sum += track.outputs[k * n + j] * static_cast<float>(track.inverse[i * n + j]);
            track.raw[k * n + i] = sum / static_cast<float>(energy);
        }
    }
}

// Over the heard pilots, per path: the raw gains' mean energy, signal and noise, and their power,
// the signal's alone: the mean product of each gain with the next one's conjugate, whose noises are
// independent. The channel turns little from pilot to pilot (32 to 43 ms: at ITU Poor's Doppler the
// product keeps 0.99 of the power).
struct PilotEnergies {
    std::vector<double> mean;
    std::vector<double> power;
    std::size_t heard = 0;
    std::size_t pairs = 0;
};

PilotEnergies pilotEnergies(const Code& code, const Baseband& frame, const Track& track) {
    const std::size_t n = track.paths;
    PilotEnergies energies{.mean = std::vector<double>(n, 0.0),
                           .power = std::vector<double>(n, 0.0)};
    for (std::size_t q = 0; q < code.pilots.size(); ++q) {
        const std::size_t slot = code.pilots[q];
        if (frame.heard[slot] == 0) continue;
        ++energies.heard;
        for (std::size_t i = 0; i < n; ++i)
            energies.mean[i] += std::norm(track.raw[slot * n + i]);
        if (q + 1 == code.pilots.size() || frame.heard[code.pilots[q + 1]] == 0) continue;
        ++energies.pairs;
        for (std::size_t i = 0; i < n; ++i)
            energies.power[i] += static_cast<double>(
                (track.raw[slot * n + i] * std::conj(track.raw[code.pilots[q + 1] * n + i]))
                    .real());
    }
    for (double& mean : energies.mean)
        mean = energies.heard == 0 ? 0.0 : mean / static_cast<double>(energies.heard);
    for (double& power : energies.power)
        power =
            energies.pairs == 0 ? 0.0 : std::max(0.0, power / static_cast<double>(energies.pairs));
    return energies;
}

// The noise reading holds the receiver's noise and every path's chips, s_j E^2 P_j: the receiver's
// is what is left without them. It resolves no finer than its own standard error: the noise
// reading's (an average of exponential readings, std = mean / sqrt(count)) and the powers'.
double thermalNoise(const Code& code, const Paths& paths, const PilotEnergies& energies) {
    const double e2 = std::pow(code.reference_energy, 2);
    double noise = paths.noise;
    double variance = std::pow(paths.noise, 2) /
                      static_cast<double>(std::max<std::size_t>(paths.noise_readings, 1));
    for (std::size_t j = 0; j < energies.mean.size(); ++j) {
        const double share = paths.noise_shares[j] * e2;
        noise -= share * energies.power[j];
        variance += std::pow(share * energies.mean[j], 2) /
                    static_cast<double>(std::max<std::size_t>(energies.pairs, 1));
    }
    return std::max(noise, std::sqrt(variance));
}

// The noise model of a slot's correlations: the receiver's noise (shaped by R) and, in each path's,
// the other paths' chips.
void modelNoise(const Code& code, const Baseband& frame, const Paths& paths, Track& track) {
    const std::size_t n = track.paths;
    const double e2 = std::pow(code.reference_energy, 2);
    const PilotEnergies energies = pilotEnergies(code, frame, track);
    track.power = energies.power;
    track.thermal_noise = thermalNoise(code, paths, energies);
    track.interference.assign(n, 0.0);
    for (std::size_t i = 0; i < n; ++i)
        for (std::size_t j = 0; j < n; ++j) {
            if (j == i) continue;
            const double lag_samples = paths.delays_samples[i] - paths.delays_samples[j];
            track.interference[i] +=
                chipInterference(code.geometry, lag_samples) * e2 * track.power[j];
        }
    track.raw_noise.assign(n, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
        double noise = track.thermal_noise * track.inverse[i * n + i];
        for (std::size_t k = 0; k < n; ++k)
            noise += std::pow(track.inverse[i * n + k], 2) * track.interference[k];
        track.raw_noise[i] = noise / e2;
    }
}

}  // namespace

void startTrack(const Code& code, const Baseband& frame, const Paths& paths, Track& track) {
    const std::size_t n = paths.delays_samples.size();
    track.paths = n;
    track.coupling.assign(n * n, 0.0);
    for (std::size_t i = 0; i < n; ++i)
        for (std::size_t j = 0; j < n; ++j)
            track.coupling[i * n + j] =
                pulseCorrelation(code.geometry, paths.delays_samples[i] - paths.delays_samples[j]);
    track.outputs.assign(code.slots * n, dsp::Complex{});
    track.raw.assign(code.slots * n, dsp::Complex{});
    readSlots(code, frame, paths, track);
    modelNoise(code, frame, paths, track);
    track.soft.assign(code.slots, 0.0);
    for (const std::size_t slot : code.pilots)
        track.soft[slot] = frame.heard[slot] != 0 ? 1.0 : 0.0;
    if (!track.fft || track.fft->length() != fftLengthFor(code.slots))
        track.fft = std::make_unique<dsp::Fft>(fftLengthFor(code.slots));
    track.estimate.assign(code.slots * n, dsp::Complex{});
    track.estimate_error.assign(code.slots * n, 0.0);
}

// The width the pilots predict themselves best with, read back as the Gaussian Doppler spread
// whose optimal width it is at the pilots' rate for the strongest path.
void fitDoppler(const Code& code, Track& track) {
    const double width_s = crossValidatedWidth(code, track);
    const auto strongest =
        static_cast<std::size_t>(std::ranges::max_element(track.power) - track.power.begin());
    const double rate_hz = observationRate(code, track);
    double best_mismatch = std::numeric_limits<double>::infinity();
    const std::size_t points = gridPoints(kLowestSigmaHz, highestSigmaHz(code), kSigmaRatio);
    for (std::size_t k = 0; k < points; ++k) {
        const double sigma = kLowestSigmaHz * std::pow(kSigmaRatio, static_cast<double>(k));
        const double fitted =
            optimalWidth(code, sigma, track.power[strongest], track.raw_noise[strongest], rate_hz);
        const double mismatch = std::abs(std::log(fitted / width_s));
        if (mismatch < best_mismatch) {
            best_mismatch = mismatch;
            track.doppler_sigma_hz = sigma;
        }
    }
}

void smooth(const Code& code, Track& track) {
    const double rate_hz = observationRate(code, track);
    for (std::size_t path = 0; path < track.paths; ++path) {
        const double width_s = optimalWidth(code, track.doppler_sigma_hz, track.power[path],
                                            track.raw_noise[path], rate_hz);
        kernelSpectra(code, width_s, track);
        weightSums(code, track);
        estimatePath(code, path, track);
        const double bias = smoothingBias(width_s, track.doppler_sigma_hz, track.power[path]);
        for (std::size_t k = 0; k < code.slots; ++k)
            track.estimate_error[k * track.paths + path] += bias;
    }
}

}  // namespace ultra::phy::spread
