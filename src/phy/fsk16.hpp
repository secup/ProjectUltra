#pragma once

// The tone ACK's bank of 16 orthogonal tones, one symbol each (docs/design/phy.md, Tone ACK).

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <vector>

#include "base/band.hpp"
#include "dsp/fft.hpp"
#include "phy/soft_bits.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::phy {

inline constexpr int kFsk16Tones = 16;
inline constexpr int kFsk16BitsPerSymbol = 4;

// A band's tones, on the bins of an FFT of one symbol.
struct ToneBank {
    std::size_t symbol_samples;
    std::size_t first_bin;
    std::size_t spacing_bins;
    std::span<const std::size_t> noise_bins;  // where the noise is read, from the lowest up

    constexpr std::size_t bin(std::size_t tone) const { return first_bin + spacing_bins * tone; }
    // Whether the noise is read on the tones themselves, 15 of a symbol's 16 holding noise alone.
    constexpr bool noiseOnTones() const { return noise_bins.front() == first_bin; }
};

// Wideband: 1024-sample symbols, the tones 3 bins apart (468.75-2578.125 Hz), noise read on the two
// bins between each tone and the next.
inline constexpr std::array<std::size_t, 30> kWideNoiseBins = [] {
    std::array<std::size_t, 30> bins{};
    for (std::size_t k = 0; k < bins.size(); ++k)
        bins[k] = 11 + 3 * (k / 2) + k % 2;
    return bins;
}();
inline constexpr ToneBank kWideTones{
    .symbol_samples = 1024, .first_bin = 10, .spacing_bins = 3, .noise_bins = kWideNoiseBins};
// 500 Hz: 2048-sample symbols, the tones on neighbouring bins, 23.4 Hz apart (1335.9-1687.5 Hz),
// noise read on the tones themselves: beside them only a 500 Hz filter's skirts are left, which
// would read it low.
inline constexpr std::array<std::size_t, 16> kNarrowNoiseBins = [] {
    std::array<std::size_t, 16> bins{};
    for (std::size_t k = 0; k < bins.size(); ++k)
        bins[k] = 57 + k;
    return bins;
}();
inline constexpr ToneBank kNarrowTones{
    .symbol_samples = 2048, .first_bin = 57, .spacing_bins = 1, .noise_bins = kNarrowNoiseBins};

// A band's bank. Throws std::invalid_argument for a value outside the enum.
constexpr const ToneBank& toneBankOf(Band band) {
    switch (band) {
        case Band::Wide:
            return kWideTones;
        case Band::Narrow:
            return kNarrowTones;
    }
    throw std::invalid_argument("not a band");
}

// Appends one symbol of tone `tone` (0..15). Every tone completes whole cycles in a symbol, so the
// phase is continuous from any symbol to the next.
void fsk16AppendTone(const ToneBank& bank, int tone, double amplitude, std::vector<float>& audio);

// Appends one symbol per 4 coded bits (one bit per element, MSB first, Gray-mapped onto the tone
// index).
void fsk16Modulate(const ToneBank& bank, std::span<const std::uint8_t> bits, double amplitude,
                   std::vector<float>& audio);

class Fsk16Demodulator {
   public:
    explicit Fsk16Demodulator(const ToneBank& bank);

    // Soft bits, 4 per symbol on `grid` (positive: 0), read from the frame's analytic signal
    // after mixing by -cfo_hz. llrs.size() must be 4 * grid.count.
    FrameQuality demodulate(std::span<const dsp::Complex> analytic, const SymbolGrid& grid,
                            double cfo_hz, std::span<float> llrs);

    // The last frame's tone metrics, one group of 16 per symbol: what its soft bits came from.
    const SoftSymbols& symbols() const { return symbols_; }

   private:
    // Every tone's energy and the frame's noise per bin, from the FFT of each symbol.
    double measure(std::span<const dsp::Complex> analytic, const SymbolGrid& grid, double cfo_hz);

    double noiseOfTones();

    ToneBank bank_;
    dsp::Fft fft_;
    std::vector<dsp::Complex> work_;
    std::vector<double> energies_;  // kFsk16Tones per symbol
    std::vector<double> order_;     // every heard symbol's, for noiseOfTones to order
    SoftSymbols symbols_;
};

}  // namespace ultra::phy
