// DBPSK's and DQPSK's entries in the robust-modem table (phy/robust.hpp): eight carriers whose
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

template <Modulation M>
std::size_t airBits(std::size_t min_air_bits) {
    const std::size_t per_symbol = dpskBitsPerSymbol(M);
    return (min_air_bits + per_symbol - 1) / per_symbol * per_symbol;
}

// The data symbols and the reference before them.
std::size_t frameSymbols(Modulation modulation, std::size_t air_bits) {
    assert(air_bits % dpskBitsPerSymbol(modulation) == 0);
    return air_bits / dpskBitsPerSymbol(modulation) + 1;
}

template <Modulation M>
std::size_t frameSamples(std::size_t air_bits) {
    return frameSymbols(M, air_bits) * kRobustSymbolSamples;
}

template <Modulation M>
void modulate(std::span<const std::uint8_t> air, std::size_t air_bits, double amplitude,
              std::vector<float>& audio) {
    assert(air_bits % dpskBitsPerSymbol(M) == 0);
    dpskModulate(M, airBitsOf(air, air_bits), amplitude, audio);
}

class Reader final : public RobustReader {
   public:
    Reader(Modulation modulation, std::size_t air_bits)
        : modulation_(modulation), demodulator_(modulation), reread_(air_bits) {
        reread_.bind(demodulator_.symbols());
    }
    Reader(const Reader&) = delete;
    Reader& operator=(const Reader&) = delete;
    Reader(Reader&&) = delete;
    Reader& operator=(Reader&&) = delete;
    ~Reader() override = default;

    FrameQuality read(const RobustFrameRead& frame, std::span<const dsp::Complex> analytic,
                      std::span<float> llrs) override {
        const SymbolGrid grid{.first = frame.first,
                              .stride = frame.stride,
                              .count = frameSymbols(modulation_, llrs.size())};
        return demodulator_.demodulate(analytic, grid, frame.cfo_hz, llrs, frame.residual);
    }
    bool reread(std::span<const float> air_posterior, std::span<float> llrs) override {
        return reread_.reread(air_posterior, llrs);
    }
    const SoftSymbols& symbols() const override { return demodulator_.symbols(); }
    // Each symbol is read on its own grid place: nothing past the frame.
    double tailSamples(const RobustFrameRead& /*frame*/) const override { return 0.0; }

   private:
    Modulation modulation_;
    DpskDemodulator demodulator_;
    SymbolReread reread_;
};

template <Modulation M>
std::size_t matchedCells(std::size_t air_bits) {
    return frameSymbols(M, air_bits) * kDpskCarriers;
}

template <Modulation M>
void matchedRead(std::span<const float> audio, std::size_t air_bits,
                 std::span<dsp::Complex> cells) {
    dpskMatchedRead(audio, frameSymbols(M, air_bits), cells);
}

template <Modulation M>
void cellHz(std::size_t air_bits, std::span<double> hz) {
    const std::size_t cells = matchedCells<M>(air_bits);
    assert(hz.size() == cells);
    for (std::size_t cell = 0; cell < cells; ++cell)
        hz[cell] = dpskCarrierHz(cell % kDpskCarriers);
}

// The one-pass demapper's information per coded bit at a cell SINR, every kInformationStepDb from
// kInformationLowDb to 15 dB (tests/phy/test_dpsk_shaped.cpp measures it again): DPSK DATA frames
// (1920 air bits) of random bits on AWGN, read by DpskDemodulator at the exact CFO, 40 frames a
// point (standard error under 0.003), information 1 - E[log2(1 + e^(-sL))] per bit. The cell SINR
// is the matched read's: a carrier's symbol bin over the noise's. Linear in dB between points;
// below them proportional to the SINR, above them the last point (full information by 11 dB
// DBPSK, 15 dB DQPSK).
constexpr double kInformationLowDb = -10.0;
constexpr double kInformationStepDb = 1.0;
constexpr std::array kDbpskInformation{
    0.0083, 0.0158, 0.0249, 0.0368, 0.0582, 0.0873, 0.1220, 0.1742, 0.2463,
    0.3264, 0.4235, 0.5250, 0.6450, 0.7542, 0.8464, 0.9182, 0.9640, 0.9862,
    0.9958, 0.9992, 0.9999, 1.0000, 1.0000, 1.0000, 1.0000, 1.0000,
};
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

template <Modulation M>
double bitInformation(double cell_sinr) {
    return tabulated(M == Modulation::Dqpsk ? std::span<const double>(kDqpskInformation)
                                            : std::span<const double>(kDbpskInformation),
                     cell_sinr);
}

template <Modulation M>
std::unique_ptr<RobustReader> makeReader(std::size_t air_bits) {
    return std::make_unique<Reader>(M, air_bits);
}

template <Modulation M>
RobustModem entry() {
    return {.modulation = M,
            .air_bits = airBits<M>,
            .frame_samples = frameSamples<M>,
            .modulate = modulate<M>,
            .low_hz = dpskCarrierHz(0),
            .high_hz = dpskCarrierHz(kDpskCarriers - 1),
            .shaped = ShapedEnvelope{.matched_cells = matchedCells<M>,
                                     .matched_read = matchedRead<M>,
                                     .cell_hz = cellHz<M>,
                                     .bit_information = bitInformation<M>},
            .decode = {.rereads = bitsPerSymbol(M) > 1, .residual_rule = true},
            .make_reader = makeReader<M>};
}

}  // namespace

RobustModem dpskModem(Modulation modulation) {
    assert(modulation == Modulation::Dbpsk || modulation == Modulation::Dqpsk);
    return modulation == Modulation::Dqpsk ? entry<Modulation::Dqpsk>()
                                           : entry<Modulation::Dbpsk>();
}

}  // namespace ultra::phy
