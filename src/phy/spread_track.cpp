// The spread modem's channel tracking (docs/design/phy.md, Spread robust modem): every slot's raw
// path gains by joint least squares, a Gaussian kernel smoother over the slots (leave-one-out, so
// a slot's own reading never enters its estimate), its width from the Doppler, and the estimate's
// error variance for the soft bits.

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>

#include "dsp/cholesky.hpp"
#include "phy/spread_frame.hpp"

namespace ultra::phy::spread {

namespace {

constexpr double kPilotSeconds = static_cast<double>(kSpreadPilotPeriod) * kSlotSeconds;
// The cross-validated widths: from the pilot spacing (a narrower kernel reaches no other pilot)
// to the frame, a fourth of an octave apart (the error curve is flat within that).
constexpr double kWidthRatio = 1.189207115002721;  // 2^(1/4)
// The Doppler read back from a width: from a channel at rest for a frame (1 mHz) to eight times
// the design channel's sigma_f (4 Hz), 40 a decade.
constexpr double kLowestSigmaHz = 1e-3;
constexpr double kHighestSigmaHz = 4.0;
constexpr double kSigmaRatio = 1.0592537251772889;  // 10^(1/40)

double frameSeconds(const Code& code) {
    return static_cast<double>(code.slots) * kSlotSeconds;
}

// The squared error a Gaussian kernel of std `width` (s) leaves on a Gaussian Doppler spectrum of
// std sigma_f and power `power`: P (1 - 2 E[H] + E[H^2]), H(f) = exp(-2 pi^2 width^2 f^2).
double smoothingBias(double width, double sigma_hz, double power) {
    const double a =
        4.0 * std::numbers::pi * std::numbers::pi * width * width * sigma_hz * sigma_hz;
    return power * (1.0 - 2.0 / std::sqrt(1.0 + a) + 1.0 / std::sqrt(1.0 + 2.0 * a));
}

// The width minimising bias + noise / (rate 2 sqrt(pi) width), the kernel's effective count of
// observations at `rate` a second, on a grid from a slot to four frames (a channel at rest).
double optimalWidth(double sigma_hz, double power, double noise, double rate, double frame_s) {
    double best = kSlotSeconds;
    double best_error = std::numeric_limits<double>::infinity();
    for (double width = kSlotSeconds; width < 4.0 * frame_s; width *= kSigmaRatio) {
        const double count = std::max(1.0, rate * 2.0 * std::sqrt(std::numbers::pi) * width);
        const double error = smoothingBias(width, sigma_hz, power) + noise / count;
        if (error < best_error) {
            best_error = error;
            best = width;
        }
    }
    return best;
}

// The kernel's and its square's spectra on the FFT's circle (lags past the frame are zero).
void kernelSpectra(const Code& code, double width, Track& track) {
    const std::size_t length = track.fft->length();
    track.kernel.assign(length, dsp::Complex{});
    track.kernel_squared.assign(length, dsp::Complex{});
    for (std::size_t n = 0; n < length; ++n) {
        const double lag = n < length / 2 ? static_cast<double>(n)
                                          : static_cast<double>(n) - static_cast<double>(length);
        if (std::abs(lag) >= static_cast<double>(code.slots)) continue;
        const double t = lag * kSlotSeconds;
        const double w = std::exp(-t * t / (2.0 * width * width));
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

// One path's estimate at every slot from the other slots (leave-one-out), and its noise.
void estimatePath(const Code& code, std::size_t path, Track& track) {
    std::vector<dsp::Complex> observations(code.slots);
    for (std::size_t k = 0; k < code.slots; ++k)
        observations[k] = track.raw[k * track.paths + path] * static_cast<float>(track.soft[k]);
    std::vector<dsp::Complex> spectrum;
    spectrumOf(observations, track, spectrum);
    convolve(spectrum, track.kernel, track, track.work);
    const double centre = 1.0;  // the kernel at lag 0
    for (std::size_t k = 0; k < code.slots; ++k) {
        const double weight = track.soft[k] * track.soft[k];
        const double sum = static_cast<double>(track.sums[k].real()) - centre * weight;
        const double spread = static_cast<double>(track.spreads[k].real()) - centre * weight;
        const std::size_t at = k * track.paths + path;
        const bool seen = sum > 1e-9;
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

// The width whose held-out error over the given paths ([first, last)) is least.
double crossValidatedWidth(const Code& code, std::size_t first, std::size_t last, Track& track) {
    double best = kPilotSeconds;
    double best_error = std::numeric_limits<double>::infinity();
    for (double width = kPilotSeconds; width <= frameSeconds(code); width *= kWidthRatio) {
        kernelSpectra(code, width, track);
        weightSums(code, track);
        double error = 0.0;
        for (std::size_t path = first; path < last; ++path) {
            estimatePath(code, path, track);
            error += heldOutError(code, path, track);
        }
        if (error < best_error) {
            best_error = error;
            best = width;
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
    std::size_t length = 1;
    while (length < 2 * slots)
        length *= 2;
    return length;
}

// The joint least-squares inverse of the paths' coupling (pulse correlations of their delays).
std::vector<double> couplingInverse(const Track& track) {
    const std::size_t n = track.paths;
    std::vector<double> inverse(n * n, 0.0);
    for (std::size_t column = 0; column < n; ++column) {
        std::vector<double> a = track.coupling;
        std::vector<double> b(n, 0.0);
        b[column] = 1.0;
        dsp::solveSpd(a, b);
        for (std::size_t row = 0; row < n; ++row)
            inverse[row * n + column] = b[row];
    }
    return inverse;
}

// Every slot's path outputs de-rotated by the residual CFO, and their least-squares gains.
void readSlots(const Code& code, const Baseband& frame, const Paths& paths, Track& track) {
    const std::vector<double> inverse = couplingInverse(track);
    const std::size_t n = track.paths;
    const double energy = code.reference_energy;
    for (std::size_t k = 0; k < code.slots; ++k) {
        if (frame.heard[k] == 0) continue;
        const double phase =
            -2.0 * std::numbers::pi * paths.cfo_hz * slotSeconds(frame, k, paths.drift);
        const dsp::Complex turn(static_cast<float>(std::cos(phase)),
                                static_cast<float>(std::sin(phase)));
        for (std::size_t i = 0; i < n; ++i)
            track.outputs[k * n + i] =
                correlate(code, frame, k, paths.delays[i], paths.drift) * turn;
        for (std::size_t i = 0; i < n; ++i) {
            dsp::Complex sum{};
            for (std::size_t j = 0; j < n; ++j)
                sum += track.outputs[k * n + j] * static_cast<float>(inverse[i * n + j]);
            track.raw[k * n + i] = sum / static_cast<float>(energy);
        }
    }
    for (std::size_t i = 0; i < n; ++i)
        track.raw_noise[i] = paths.noise * inverse[i * n + i] / (energy * energy);
}

}  // namespace

void startTrack(const Code& code, const Baseband& frame, const Paths& paths, Track& track) {
    const std::size_t n = paths.delays.size();
    track.paths = n;
    track.coupling.assign(n * n, 0.0);
    for (std::size_t i = 0; i < n; ++i)
        for (std::size_t j = 0; j < n; ++j)
            track.coupling[i * n + j] = pulseCorrelation(paths.delays[i] - paths.delays[j]);
    track.outputs.assign(code.slots * n, dsp::Complex{});
    track.raw.assign(code.slots * n, dsp::Complex{});
    track.raw_noise.assign(n, 0.0);
    readSlots(code, frame, paths, track);
    track.soft.assign(code.slots, 0.0);
    for (const std::size_t slot : code.pilots)
        track.soft[slot] = frame.heard[slot] != 0 ? 1.0 : 0.0;
    track.power.assign(n, 0.0);
    std::size_t heard = 0;
    for (const std::size_t slot : code.pilots) {
        heard += frame.heard[slot] != 0 ? 1 : 0;
        for (std::size_t i = 0; i < n; ++i)
            track.power[i] += std::norm(track.raw[slot * n + i]);
    }
    for (std::size_t i = 0; i < n; ++i)
        track.power[i] =
            heard == 0
                ? 0.0
                : std::max(0.0, track.power[i] / static_cast<double>(heard) - track.raw_noise[i]);
    if (!track.fft || track.fft->length() != fftLengthFor(code.slots))
        track.fft = std::make_unique<dsp::Fft>(fftLengthFor(code.slots));
    track.estimate.assign(code.slots * n, dsp::Complex{});
    track.estimate_error.assign(code.slots * n, 0.0);
}

// The width the pilots predict themselves best with, read back as the Gaussian Doppler spread
// whose optimal width it is at the pilots' rate for the strongest path.
void fitDoppler(const Code& code, Track& track) {
    const double width = crossValidatedWidth(code, 0, track.paths, track);
    const auto strongest =
        static_cast<std::size_t>(std::ranges::max_element(track.power) - track.power.begin());
    const double rate = observationRate(code, track);
    double best_mismatch = std::numeric_limits<double>::infinity();
    for (double sigma = kLowestSigmaHz; sigma <= kHighestSigmaHz; sigma *= kSigmaRatio) {
        const double fitted = optimalWidth(sigma, track.power[strongest],
                                           track.raw_noise[strongest], rate, frameSeconds(code));
        const double mismatch = std::abs(std::log(fitted / width));
        if (mismatch < best_mismatch) {
            best_mismatch = mismatch;
            track.doppler_sigma_hz = sigma;
        }
    }
}

void smooth(const Code& code, bool refit, Track& track) {
    const double rate = observationRate(code, track);
    for (std::size_t path = 0; path < track.paths; ++path) {
        const double width = refit ? crossValidatedWidth(code, path, path + 1, track)
                                   : optimalWidth(track.doppler_sigma_hz, track.power[path],
                                                  track.raw_noise[path], rate, frameSeconds(code));
        kernelSpectra(code, width, track);
        weightSums(code, track);
        estimatePath(code, path, track);
        const double bias = smoothingBias(width, track.doppler_sigma_hz, track.power[path]);
        for (std::size_t k = 0; k < code.slots; ++k)
            track.estimate_error[k * track.paths + path] += bias;
    }
}

}  // namespace ultra::phy::spread
