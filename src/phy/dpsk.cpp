#include "phy/dpsk.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>

#include "base/units.hpp"
#include "phy/soft_bits.hpp"

namespace ultra::phy {

namespace {

constexpr double kPi = std::numbers::pi;

// Each carrier's phase step per data symbol, indexed by its bits (MSB first). DQPSK's steps sit
// at odd multiples of pi/4, Gray-labelled: its first bit is the sign of the step's sine, its
// second the sign of its cosine.
constexpr std::array<double, 2> kDbpskSteps{0.0, kPi};
constexpr std::array<double, 4> kDqpskSteps{kPi / 4, 3 * kPi / 4, -kPi / 4, -3 * kPi / 4};

std::span<const double> stepsOf(Modulation modulation) {
    assert(modulation == Modulation::Dbpsk || modulation == Modulation::Dqpsk);
    return modulation == Modulation::Dqpsk ? std::span<const double>(kDqpskSteps)
                                           : std::span<const double>(kDbpskSteps);
}

std::size_t binOf(std::size_t carrier) {
    return kDpskFirstBin + kDpskSpacingBins * carrier;
}

void appendSymbol(const std::array<double, kDpskCarriers>& phases, double amplitude,
                  std::vector<float>& audio) {
    const auto length = static_cast<double>(kRobustSymbolSamples);
    for (std::size_t n = 0; n < kRobustSymbolSamples; ++n) {
        double sample = 0.0;
        for (std::size_t c = 0; c < kDpskCarriers; ++c) {
            const auto cycles = static_cast<double>((binOf(c) * n) % kRobustSymbolSamples);
            sample += std::cos(2.0 * kPi * cycles / length + phases[c]);
        }
        audio.push_back(static_cast<float>(amplitude * sample));
    }
}

// The two-symbol likelihood of one carrier's step under a Rician path held over both symbols:
// q = y_prev + e^(-j step) y_now carries the signal coherently when the step is right, and
// ln p = |q|^2 s2 / (noise (noise + 2 s2)) + ln I0(2 a |q| / (noise + 2 s2)) (docs/design/phy.md).
double stepMetric(std::complex<double> previous, std::complex<double> now, double step,
                  const RicianLaw& law, double noise) {
    const double q = std::abs(previous + std::polar(1.0, -step) * now);
    const double scatter = law.v - noise;
    const double spread = noise + 2.0 * scatter;
    return q * q * scatter / (noise * spread) + logBesselI0(2.0 * std::sqrt(law.a2) * q / spread);
}

constexpr std::array<std::size_t, kDqpskSteps.size()> kStepLabels{0, 1, 2, 3};

}  // namespace

double dpskCarrierHz(std::size_t carrier) {
    return static_cast<double>(binOf(carrier)) * kSampleRateHz /
           static_cast<double>(kRobustSymbolSamples);
}

std::size_t dpskBitsPerSymbol(Modulation modulation) {
    return kDpskCarriers * static_cast<std::size_t>(bitsPerSymbol(modulation));
}

void dpskModulate(Modulation modulation, std::span<const std::uint8_t> bits, double amplitude,
                  std::vector<float>& audio) {
    const std::span<const double> steps = stepsOf(modulation);
    const auto per_carrier = static_cast<std::size_t>(bitsPerSymbol(modulation));
    const std::size_t per_symbol = dpskBitsPerSymbol(modulation);
    assert(bits.size() % per_symbol == 0);
    // The reference: Newman's phases pi c^2 / N, the carriers' sum at a low crest.
    std::array<double, kDpskCarriers> phases{};
    for (std::size_t c = 0; c < kDpskCarriers; ++c)
        phases[c] = kPi * static_cast<double>(c * c) / static_cast<double>(kDpskCarriers);
    appendSymbol(phases, amplitude, audio);
    for (std::size_t first = 0; first + per_symbol <= bits.size(); first += per_symbol) {
        for (std::size_t c = 0; c < kDpskCarriers; ++c) {
            std::size_t value = 0;
            for (std::size_t b = 0; b < per_carrier; ++b)
                value = (value << 1) | (bits[first + c * per_carrier + b] & 1U);
            phases[c] = std::remainder(phases[c] + steps[value], 2.0 * kPi);
        }
        appendSymbol(phases, amplitude, audio);
    }
}

void dpskMatchedRead(std::span<const float> audio, std::size_t symbols,
                     std::span<dsp::Complex> cells) {
    assert(audio.size() >= symbols * kRobustSymbolSamples &&
           cells.size() == symbols * kDpskCarriers);
    const dsp::Fft fft(kRobustSymbolSamples);
    std::vector<dsp::Complex> spectrum(kRobustSymbolSamples);
    for (std::size_t s = 0; s < symbols; ++s) {
        const std::span<const float> symbol =
            audio.subspan(s * kRobustSymbolSamples, kRobustSymbolSamples);
        std::ranges::transform(symbol, spectrum.begin(),
                               [](float sample) { return dsp::Complex(sample, 0.0F); });
        fft.forward(spectrum);
        for (std::size_t c = 0; c < kDpskCarriers; ++c)
            cells[s * kDpskCarriers + c] = spectrum[binOf(c)];
    }
}

namespace {

// Each carrier's energy moments over the frame's measured symbols; none when a carrier has none.
std::optional<std::array<EnergyMoments, kDpskCarriers>> carrierMoments(
    std::span<const std::complex<double>> bins, std::size_t symbols) {
    std::array<EnergyMoments, kDpskCarriers> moments{};
    for (std::size_t c = 0; c < kDpskCarriers; ++c) {
        double sum = 0.0;
        double sum_squares = 0.0;
        std::size_t count = 0;
        for (std::size_t k = 0; k < symbols; ++k) {
            const double energy = std::norm(bins[k * kDpskCarriers + c]);
            if (energy == 0.0) continue;
            sum += energy;
            sum_squares += energy * energy;
            ++count;
        }
        if (count == 0) return std::nullopt;
        const double mean = sum / static_cast<double>(count);
        moments[c] = {.mean = mean,
                      .variance = sum_squares / static_cast<double>(count) - mean * mean};
    }
    return moments;
}

}  // namespace

DpskDemodulator::DpskDemodulator(Modulation modulation)
    : modulation_(modulation), fft_(kRobustSymbolSamples), work_(kRobustSymbolSamples) {}

FrameQuality DpskDemodulator::demodulate(std::span<const dsp::Complex> analytic,
                                         const SymbolGrid& grid, double cfo_hz,
                                         std::span<float> llrs, ResidualCfo residual) {
    assert(grid.count >= 1 && llrs.size() == dpskBitsPerSymbol(modulation_) * (grid.count - 1));
    std::ranges::fill(llrs, 0.0f);
    const std::span<const double> steps = stepsOf(modulation_);
    const auto per_carrier = static_cast<std::size_t>(bitsPerSymbol(modulation_));
    symbols_.reset(std::span(kStepLabels).first(steps.size()), per_carrier,
                   (grid.count - 1) * kDpskCarriers);
    measure(analytic, grid, cfo_hz);
    const ResidualReading reading = residualCfo(grid);
    const bool remove = residual == ResidualCfo::Remove ||
                        (residual == ResidualCfo::Significant && reading.significant);
    const double residual_hz = remove ? reading.hz : 0.0;
    if (residual_hz != 0.0) measure(analytic, grid, cfo_hz + residual_hz);
    // Each carrier's law over the frame: a carrier in a fade weighs less.
    const std::optional<std::array<EnergyMoments, kDpskCarriers>> moments =
        carrierMoments(bins_, grid.count);
    if (!moments)
        return {.noise_per_bin = 0.0,
                .signal_per_bin = 0.0,
                .residual_cfo_hz = 0.0,
                .residual_estimate_hz = 0.0};
    std::array<RicianLaw, kDpskCarriers> laws{};
    ricianLaws(*moments, noise_, laws);
    double signal = 0.0;
    for (const RicianLaw& law : laws)
        signal += (law.a2 + law.v - noise_) / kDpskCarriers;
    for (std::size_t k = 1; k < grid.count; ++k) {
        for (std::size_t c = 0; c < kDpskCarriers; ++c) {
            const std::complex<double> previous = bins_[(k - 1) * kDpskCarriers + c];
            const std::complex<double> now = bins_[k * kDpskCarriers + c];
            if (previous == 0.0 || now == 0.0) continue;
            const std::size_t group = (k - 1) * kDpskCarriers + c;
            for (std::size_t h = 0; h < steps.size(); ++h) {
                symbols_.metric[group * steps.size() + h] =
                    stepMetric(previous, now, steps[h], laws[c], noise_);
            }
        }
    }
    softBits(symbols_, llrs);
    return {.noise_per_bin = noise_,
            .signal_per_bin = signal,
            .residual_cfo_hz = residual_hz,
            .residual_estimate_hz = reading.hz};
}

// A symbol the span does not hold leaves its bins at 0: no evidence either way. Mixing runs on the
// absolute sample index, so the carriers' phases stay continuous from symbol to symbol.
void DpskDemodulator::measure(std::span<const dsp::Complex> analytic, const SymbolGrid& grid,
                              double cfo_hz) {
    bins_.assign(grid.count * kDpskCarriers, 0.0);
    double noise = 0.0;
    double signal = 0.0;
    std::size_t noise_count = 0;
    std::size_t heard = 0;
    for (std::size_t k = 0; k < grid.count; ++k) {
        const long long start = std::llround(grid.first + static_cast<double>(k) * grid.stride);
        if (start < 0 || static_cast<std::size_t>(start) + kRobustSymbolSamples > analytic.size())
            continue;
        if (!heardSymbol(analytic.subspan(static_cast<std::size_t>(start), kRobustSymbolSamples)))
            continue;
        ++heard;
        for (std::size_t n = 0; n < kRobustSymbolSamples; ++n) {
            const auto index = static_cast<std::size_t>(start) + n;
            const double turns =
                std::fmod(cfo_hz * static_cast<double>(index) / kSampleRateHz, 1.0);
            const std::complex<double> mix = std::polar(1.0, -2.0 * kPi * turns);
            work_[n] = analytic[index] *
                       dsp::Complex(static_cast<float>(mix.real()), static_cast<float>(mix.imag()));
        }
        fft_.forward(work_);
        for (std::size_t c = 0; c < kDpskCarriers; ++c) {
            bins_[k * kDpskCarriers + c] = std::complex<double>(work_[binOf(c)]);
            signal += std::norm(bins_[k * kDpskCarriers + c]);
            // The bins between this carrier and the next carry noise alone.
            for (std::size_t gap = 1; c + 1 < kDpskCarriers && gap < kDpskSpacingBins; ++gap) {
                noise += std::norm(std::complex<double>(work_[binOf(c) + gap]));
                ++noise_count;
            }
        }
    }
    noise_ = noise_count > 0 ? noise / static_cast<double>(noise_count) : 0.0;
    // The FFT's own rounding is noise too: a noiseless frame still gives finite soft bits.
    const double eps = std::numeric_limits<float>::epsilon();
    const double per_bin =
        signal / static_cast<double>(std::max<std::size_t>(1, heard * kDpskCarriers));
    noise_ = std::max(noise_,
                      eps * eps * std::log2(static_cast<double>(kRobustSymbolSamples)) * per_bin);
}

// Every step is a multiple of 2 pi / M from the first, so z^M = (y_now conj(y_prev))^M turns by M
// times the residual CFO's rotation per symbol whatever was sent (Viterbi and Viterbi; |z| weights
// each carrier by its strength). Unambiguous within pi / M per symbol: 11.7 Hz DBPSK, 5.9 Hz DQPSK.
DpskDemodulator::ResidualReading DpskDemodulator::residualCfo(const SymbolGrid& grid) const {
    const std::span<const double> steps = stepsOf(modulation_);
    const auto order = static_cast<double>(steps.size());
    std::complex<double> sum = 0.0;
    double weight2 = 0.0;              // sum of w^2
    std::complex<double> double2 = 0;  // sum of w^2 e^(2ja)
    for (std::size_t k = 1; k < grid.count; ++k) {
        for (std::size_t c = 0; c < kDpskCarriers; ++c) {
            const std::complex<double> z =
                bins_[k * kDpskCarriers + c] * std::conj(bins_[(k - 1) * kDpskCarriers + c]);
            if (z == 0.0) continue;
            const double w = std::abs(z);
            const double a = order * (std::arg(z) - steps[0]);
            sum += w * std::polar(1.0, a);
            weight2 += w * w;
            double2 += w * w * std::polar(1.0, 2.0 * a);
        }
    }
    if (sum == 0.0) return {};
    const double angle = std::arg(sum);
    const double turn_per_symbol = angle / order;
    const double residual_hz = turn_per_symbol * kSampleRateHz / (2.0 * kPi * grid.stride);
    // The angle's standard error (delta method): each term's spread across the mean direction,
    // sum w^2 sin^2(a - angle) = (sum w^2 - Re(e^(-2j angle) sum w^2 e^(2ja))) / 2, over |sum|^2.
    const double across = 0.5 * (weight2 - std::real(std::polar(1.0, -2.0 * angle) * double2));
    const double sigma_hz = std::sqrt(std::max(0.0, across)) / std::abs(sum) / order *
                            kSampleRateHz / (2.0 * kPi * grid.stride);
    // Significant when the phasor stands out of noise's (|sum|^2 / sum w^2 is Exp(1) when the
    // angles are random, the Rayleigh test: below it the normal law of the angle does not hold) and
    // the residual stands kResidualSignificance standard errors from the chirp's reading. At the
    // floor the reading is noise anywhere in its range; a weak reading is still the CRC's to judge
    // (docs/design/phy.md).
    const bool phased = std::norm(sum) > kResidualRayleigh * weight2;
    return {.hz = residual_hz,
            .significant = phased && std::abs(residual_hz) >= kResidualSignificance * sigma_hz};
}

}  // namespace ultra::phy
