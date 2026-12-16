// DQPSK's entry in the robust-modem table (phy/robust.hpp): eight carriers whose
// first symbol is the phase reference, read by DpskDemodulator.

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/units.hpp"
#include "phy/dpsk.hpp"
#include "phy/robust.hpp"

namespace ultra::phy {

namespace {

std::size_t airBits(std::size_t min_air_bits) {
    const std::size_t per_symbol = kDpskBitsPerSymbol;
    return (min_air_bits + per_symbol - 1) / per_symbol * per_symbol;
}

// The data symbols and the reference before them.
std::size_t frameSymbols(std::size_t air_bits) {
    assert(air_bits % kDpskBitsPerSymbol == 0);
    return air_bits / kDpskBitsPerSymbol + 1;
}

std::size_t frameSamples(std::size_t air_bits) {
    return frameSymbols(air_bits) * kRobustSymbolSamples;
}

void modulate(std::span<const std::uint8_t> air, std::size_t air_bits, double amplitude,
              std::vector<float>& audio) {
    assert(air_bits % kDpskBitsPerSymbol == 0);
    dpskModulate(airBitsOf(air, air_bits), amplitude, audio);
}

class Reader final : public RobustReader {
   public:
    explicit Reader(std::size_t air_bits) : reread_(air_bits) {
        reread_.bind(demodulator_.symbols());
    }
    Reader(const Reader&) = delete;
    Reader& operator=(const Reader&) = delete;
    Reader(Reader&&) = delete;
    Reader& operator=(Reader&&) = delete;
    ~Reader() override = default;

    FrameQuality read(const RobustFrameRead& frame, std::span<const dsp::Complex> analytic,
                      std::span<float> llrs) override {
        const SymbolGrid grid{
            .first = frame.first, .stride = frame.stride, .count = frameSymbols(llrs.size())};
        return demodulator_.demodulate(analytic, grid, frame.cfo_hz, llrs, frame.residual);
    }
    bool reread(std::span<const float> air_posterior, std::span<float> llrs) override {
        return reread_.reread(air_posterior, llrs);
    }
    const SoftSymbols& symbols() const override { return demodulator_.symbols(); }
    // Each symbol is read on its own grid place: nothing past the frame.
    double tailSamples(const RobustFrameRead& /*frame*/) const override { return 0.0; }

   private:
    DpskDemodulator demodulator_;
    SymbolReread reread_;
};

std::size_t matchedCells(std::size_t air_bits) {
    return frameSymbols(air_bits) * kDpskCarriers;
}

void matchedRead(std::span<const float> audio, std::size_t air_bits,
                 std::span<dsp::Complex> cells) {
    dpskMatchedRead(audio, frameSymbols(air_bits), cells);
}

void cellHz(std::size_t air_bits, std::span<double> hz) {
    const std::size_t cells = matchedCells(air_bits);
    assert(hz.size() == cells);
    for (std::size_t cell = 0; cell < cells; ++cell)
        hz[cell] = dpskCarrierHz(cell % kDpskCarriers);
}

// The one-pass demapper's information per coded bit at a cell SINR, every kInformationStepDb from
// kInformationLowDb to 15 dB (tests/phy/test_dpsk_shaped.cpp measures it again): DPSK DATA frames
// (1920 air bits) of random bits on AWGN, read by DpskDemodulator at the exact CFO, 40 frames a
// point (standard error under 0.003), information 1 - E[log2(1 + e^(-sL))] per bit. The cell SINR
// is the matched read's: a carrier's symbol bin over the noise's. Linear in dB between points;
// below them proportional to the SINR, above them the last point (full information by 15 dB).
constexpr double kInformationLowDb = -10.0;
constexpr double kInformationStepDb = 1.0;
constexpr std::array kDqpskInformation{
    0.0023, 0.0057, 0.0106, 0.0178, 0.0295, 0.0413, 0.0652, 0.0900, 0.1243,
    0.1694, 0.2244, 0.2958, 0.3831, 0.4706, 0.5620, 0.6587, 0.7401, 0.8168,
    0.8828, 0.9312, 0.9653, 0.9854, 0.9950, 0.9980, 0.9997, 1.0000,
};

double tabulated(std::span<const double> table, double cell_sinr) {
    if (!(cell_sinr > 0.0)) return 0.0;
    const double low = powerRatioFromDb(kInformationLowDb);
    if (cell_sinr <= low) return table.front() * cell_sinr / low;
    const double position = (dbFromPowerRatio(cell_sinr) - kInformationLowDb) / kInformationStepDb;
    const auto last = static_cast<double>(table.size() - 1);
    if (position >= last) return table.back();
    const auto i = static_cast<std::size_t>(position);
    const double t = position - static_cast<double>(i);
    return table[i] + t * (table[i + 1] - table[i]);
}

double bitInformation(double cell_sinr) {
    return tabulated(kDqpskInformation, cell_sinr);
}

std::unique_ptr<RobustReader> makeReader(std::size_t air_bits) {
    return std::make_unique<Reader>(air_bits);
}

}  // namespace

RobustModem dpskModem() {
    return {.modulation = Modulation::Dqpsk,
            .air_bits = airBits,
            .frame_samples = frameSamples,
            .modulate = modulate,
            .low_hz = dpskCarrierHz(0),
            .high_hz = dpskCarrierHz(kDpskCarriers - 1),
            .shaped = ShapedEnvelope{.matched_cells = matchedCells,
                                     .matched_read = matchedRead,
                                     .cell_hz = cellHz,
                                     .bit_information = bitInformation},
            .decode = {.rereads = kDpskBitsPerCarrier > 1, .residual_rule = true},
            .make_reader = makeReader};
}

}  // namespace ultra::phy
