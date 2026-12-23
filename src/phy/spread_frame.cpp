#include "phy/spread_frame.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <numbers>

#include "base/bits.hpp"
#include "base/units.hpp"
#include "dsp/cholesky.hpp"
#include "phy/spread.hpp"

namespace ultra::phy {

namespace {

// The chips' signs: a maximal-length sequence of x^15 + x + 1 (period 32767, longer than any frame,
// so no two slots of a frame share a chip pattern), from the all-ones state.
constexpr std::uint32_t kPnSeed = 0x7FFFU;
constexpr int kPnDegree = 15;

std::vector<std::int8_t> chipSigns(std::size_t count) {
    std::vector<std::int8_t> signs(count);
    std::uint32_t state = kPnSeed;
    for (std::int8_t& sign : signs) {
        const std::uint32_t out = state & 1U;
        const std::uint32_t feedback = out ^ ((state >> 1U) & 1U);
        state = (state >> 1U) | (feedback << (kPnDegree - 1));
        sign = out != 0U ? std::int8_t{-1} : std::int8_t{1};
    }
    return signs;
}

// Chip n's axis: MSK alternates the in-phase and quadrature chips, j^n.
dsp::Complex axis(std::size_t chip) {
    constexpr std::array<dsp::Complex, 4> kAxes{dsp::Complex{1.0F, 0.0F}, dsp::Complex{0.0F, 1.0F},
                                                dsp::Complex{-1.0F, 0.0F},
                                                dsp::Complex{0.0F, -1.0F}};
    return kAxes[chip % 4];
}

// The rising half of a chip's pulse at sample u of its chip (the falling half is cos).
double risingHalf(const SpreadGeometry& geometry, std::size_t u) {
    return std::sin(std::numbers::pi * static_cast<double>(u) /
                    static_cast<double>(geometry.pulseSamples()));
}

std::size_t slotsOf(std::size_t air_bits) {
    assert(air_bits % kSpreadBlockAirBits == 0);
    return air_bits / kSpreadBlockAirBits * kSpreadBlockSlots;
}

// Every chip's complex value: its axis, its PN sign and its slot's symbol (pilots +1; air bit 0
// sends +1).
std::vector<dsp::Complex> chipValues(const SpreadGeometry& geometry,
                                     std::span<const std::uint8_t> air, std::size_t air_bits) {
    const std::size_t slots = slotsOf(air_bits);
    const std::vector<std::int8_t> signs = chipSigns(slots * geometry.slot_chips);
    std::vector<dsp::Complex> chips(signs.size());
    std::size_t bit = 0;
    for (std::size_t slot = 0; slot < slots; ++slot) {
        float symbol = 1.0F;
        if (!spreadPilotSlot(slot)) {
            symbol = bitOf(air, bit) != 0 ? -1.0F : 1.0F;
            ++bit;
        }
        for (std::size_t c = 0; c < geometry.slot_chips; ++c) {
            const std::size_t n = slot * geometry.slot_chips + c;
            chips[n] = axis(n) * (symbol * static_cast<float>(signs[n]));
        }
    }
    return chips;
}

}  // namespace

std::size_t spreadAirBits(std::size_t min_air_bits) {
    const std::size_t blocks = (min_air_bits + kSpreadBlockAirBits - 1) / kSpreadBlockAirBits;
    return blocks * kSpreadBlockAirBits;
}

std::size_t spreadFrameSamples(const SpreadGeometry& geometry, std::size_t air_bits) {
    return slotsOf(air_bits) * geometry.slotSamples();
}

// Sample t lies in chip n at its sample u: chip n's rising half and chip n-1's falling
// half, on orthogonal axes, so |s|^2 = sin^2 + cos^2 = 1. Chip -1 is the last chip (cyclic).
void spreadModulate(const SpreadGeometry& geometry, std::span<const std::uint8_t> air,
                    std::size_t air_bits, double amplitude, std::vector<float>& audio) {
    const std::vector<dsp::Complex> chips = chipValues(geometry, air, air_bits);
    const std::size_t samples = spreadFrameSamples(geometry, air_bits);
    const double step = 2.0 * std::numbers::pi * kChannelCentreHz / kSampleRateHz;
    audio.reserve(audio.size() + samples);
    for (std::size_t t = 0; t < samples; ++t) {
        const std::size_t n = t / geometry.chip_samples;
        const std::size_t u = t % geometry.chip_samples;
        const std::size_t previous = (n + chips.size() - 1) % chips.size();
        const double rise = risingHalf(geometry, u);
        const double fall = risingHalf(geometry, u + geometry.chip_samples);
        const std::complex<double> s =
            std::complex<double>(chips[n]) * rise + std::complex<double>(chips[previous]) * fall;
        const std::complex<double> carrier = std::polar(1.0, step * static_cast<double>(t));
        audio.push_back(static_cast<float>(amplitude * (s * carrier).real()));
    }
}

namespace spread {

double pulseCorrelation(const SpreadGeometry& geometry, double lag_samples) {
    const double x = std::abs(lag_samples) / static_cast<double>(geometry.pulseSamples());
    if (x >= 1.0) return 0.0;
    // The continuous half-sine's autocorrelation over its energy.
    return (1.0 - x) * std::cos(std::numbers::pi * x) +
           std::sin(std::numbers::pi * x) / std::numbers::pi;
}

// Slot k's reference is its chips' pulses sent as +1, from the slot's start.
Code makeCode(const SpreadGeometry& geometry, std::size_t air_bits) {
    Code code;
    code.geometry = geometry;
    code.air_bits = air_bits;
    code.slots = slotsOf(air_bits);
    const std::vector<std::uint8_t> zeros((air_bits + 7) / 8, 0);
    const std::vector<dsp::Complex> chips = chipValues(geometry, zeros, air_bits);
    code.references.assign(code.slots * code.geometry.referenceSamples(), dsp::Complex{});
    for (std::size_t slot = 0; slot < code.slots; ++slot) {
        (spreadPilotSlot(slot) ? code.pilots : code.data).push_back(slot);
        dsp::Complex* reference = code.references.data() + slot * code.geometry.referenceSamples();
        for (std::size_t c = 0; c < code.geometry.slot_chips; ++c) {
            const dsp::Complex chip = chips[slot * code.geometry.slot_chips + c];
            for (std::size_t m = 0; m < code.geometry.pulseSamples(); ++m)
                reference[c * code.geometry.chip_samples + m] +=
                    chip * static_cast<float>(risingHalf(code.geometry, m));
        }
    }
    for (std::size_t m = 0; m < code.geometry.referenceSamples(); ++m)
        code.reference_energy += std::norm(code.references[m]);
    return code;
}

void mixFrame(const Code& code, std::span<const dsp::Complex> analytic, const RobustFrameRead& read,
              std::array<double, 2> reach, Baseband& out) {
    const std::size_t slots = code.slots;
    out.scale = read.stride / static_cast<double>(kRobustSymbolSamples);
    const double length = static_cast<double>(slots * code.geometry.slotSamples()) * out.scale;
    const auto start = static_cast<std::ptrdiff_t>(std::floor(read.first - reach[0]));
    const auto end = static_cast<std::ptrdiff_t>(std::ceil(read.first + length + reach[1]));
    out.origin = read.first - static_cast<double>(start);
    out.samples.assign(static_cast<std::size_t>(end - start), dsp::Complex{});
    const double step = -2.0 * std::numbers::pi * (kChannelCentreHz + read.cfo_hz) / kSampleRateHz;
    for (std::ptrdiff_t at = std::max<std::ptrdiff_t>(start, 0);
         at < std::min<std::ptrdiff_t>(end, static_cast<std::ptrdiff_t>(analytic.size())); ++at) {
        const double phase = step * (static_cast<double>(at) - read.first);
        out.samples[static_cast<std::size_t>(at - start)] =
            analytic[static_cast<std::size_t>(at)] *
            dsp::Complex(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase)));
    }
    out.heard.assign(slots, 0);
    for (std::size_t slot = 0; slot < slots; ++slot) {
        const auto first = static_cast<std::ptrdiff_t>(std::lround(
            out.origin + static_cast<double>(slot * code.geometry.slotSamples()) * out.scale));
        for (std::size_t m = 0; m < code.geometry.referenceSamples() && out.heard[slot] == 0; ++m) {
            const std::ptrdiff_t at = first + static_cast<std::ptrdiff_t>(m);
            out.heard[slot] = at >= 0 && at < static_cast<std::ptrdiff_t>(out.samples.size()) &&
                              out.samples[static_cast<std::size_t>(at)] != dsp::Complex{};
        }
    }
}

dsp::Complex correlate(const Code& code, const Baseband& frame, std::size_t slot,
                       double delay_samples, double drift) {
    const double at =
        frame.origin + delay_samples +
        static_cast<double>(slot * code.geometry.slotSamples()) * frame.scale * (1.0 + drift);
    const auto first = static_cast<std::ptrdiff_t>(std::lround(at));
    const dsp::Complex* reference =
        code.references.data() + slot * code.geometry.referenceSamples();
    const auto size = static_cast<std::ptrdiff_t>(frame.samples.size());
    const std::ptrdiff_t low = std::max<std::ptrdiff_t>(0, -first);
    const std::ptrdiff_t high = std::min<std::ptrdiff_t>(
        static_cast<std::ptrdiff_t>(code.geometry.referenceSamples()), size - first);
    float re = 0.0F;
    float im = 0.0F;
    for (std::ptrdiff_t m = low; m < high; ++m) {
        const dsp::Complex x = frame.samples[static_cast<std::size_t>(first + m)];
        const dsp::Complex r = reference[m];
        re += x.real() * r.real() + x.imag() * r.imag();
        im += x.imag() * r.real() - x.real() * r.imag();
    }
    return {re, im};
}

double slotSeconds(const Code& code, const Baseband& frame, std::size_t slot, double drift) {
    return (static_cast<double>(slot) + 0.5) * static_cast<double>(code.geometry.slotSamples()) *
           frame.scale * (1.0 + drift) / kSampleRateHz;
}

double chipInterference(const SpreadGeometry& geometry, double offset_samples) {
    const auto chip = static_cast<double>(geometry.chip_samples);
    const auto reach =
        static_cast<std::ptrdiff_t>(geometry.pulseSamples() / geometry.chip_samples) + 1;
    const std::ptrdiff_t own = std::lround(-offset_samples / chip);
    double sum = 0.0;
    for (std::ptrdiff_t k = own - reach; k <= own + reach; ++k) {
        // Only the chip that lines up with itself (lag 0 at offset 0) is coherent.
        if (k == 0) continue;
        sum +=
            std::pow(pulseCorrelation(geometry, offset_samples + static_cast<double>(k) * chip), 2);
    }
    return sum / static_cast<double>(geometry.slot_chips);
}

// Two paths 14 samples apart reach the bound (their pulse correlation squared is 1/2): closer,
// the pair is better read as one, whose single estimate keeps its noise (3 dB lost on each beats
// the pair's shared energy, which the single path keeps). A third path between two counts too,
// which a bound on pairs would miss. Measured: a bound of 4 decodes the same frames on ITU Good
// at -11 and -10 dB (200 frames each, paired seeds).
constexpr double kMostNoiseGain = 2.0;

bool resolvePaths(const SpreadGeometry& geometry, std::span<const double> delays_samples,
                  std::vector<double>& inverse) {
    const std::size_t n = delays_samples.size();
    inverse.assign(n * n, 0.0);
    std::vector<double> coupling(n * n);
    std::vector<double> column(n);
    for (std::size_t c = 0; c < n; ++c) {
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = 0; j < n; ++j)
                coupling[i * n + j] =
                    pulseCorrelation(geometry, delays_samples[i] - delays_samples[j]);
        std::ranges::fill(column, 0.0);
        column[c] = 1.0;
        dsp::solveSpd(coupling, column);
        for (std::size_t row = 0; row < n; ++row)
            inverse[row * n + c] = column[row];
    }
    for (std::size_t i = 0; i < n; ++i)
        if (!(inverse[i * n + i] <= kMostNoiseGain)) return false;
    return true;
}

void blockSums(const Code& code, const Baseband& frame, PilotOutputs outputs,
               std::array<double, 2> cfo_drift, std::vector<dsp::Complex>& sums) {
    const auto [cfo_hz, drift] = cfo_drift;
    const std::size_t blocks = code.pilots.size() / code.geometry.blockPilots();
    const std::size_t points = outputs.points;
    sums.assign(blocks * points, dsp::Complex{});
    for (std::size_t q = 0; q < blocks * code.geometry.blockPilots(); ++q) {
        const double phase =
            -2.0 * std::numbers::pi * cfo_hz * slotSeconds(code, frame, code.pilots[q], drift);
        const dsp::Complex turn(static_cast<float>(std::cos(phase)),
                                static_cast<float>(std::sin(phase)));
        dsp::Complex* row = sums.data() + (q / code.geometry.blockPilots()) * points;
        for (std::size_t g = 0; g < points; ++g)
            row[g] += outputs.values[q * points + g] * turn;
    }
}

}  // namespace spread

}  // namespace ultra::phy
