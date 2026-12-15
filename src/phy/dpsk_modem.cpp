// DBPSK's and DQPSK's entries in the robust-modem table (phy/robust.hpp): eight carriers whose
// first symbol is the phase reference, read by DpskDemodulator.

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "base/rung.hpp"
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
template <Modulation M>
std::size_t frameSamples(std::size_t air_bits) {
    assert(air_bits % dpskBitsPerSymbol(M) == 0);
    return (air_bits / dpskBitsPerSymbol(M) + 1) * kRobustSymbolSamples;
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
                              .count = llrs.size() / dpskBitsPerSymbol(modulation_) + 1};
        return demodulator_.demodulate(analytic, grid, frame.cfo_hz, llrs, frame.residual);
    }
    bool reread(std::span<const float> air_posterior, std::span<float> llrs) override {
        return reread_.reread(air_posterior, llrs);
    }
    const SoftSymbols& symbols() const override { return demodulator_.symbols(); }

   private:
    Modulation modulation_;
    DpskDemodulator demodulator_;
    SymbolReread reread_;
};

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
            .decode = {.rereads = bitsPerSymbol(M) > 1},
            .make_reader = makeReader<M>};
}

}  // namespace

RobustModem dpskModem(Modulation modulation) {
    assert(modulation == Modulation::Dbpsk || modulation == Modulation::Dqpsk);
    return modulation == Modulation::Dqpsk ? entry<Modulation::Dqpsk>()
                                           : entry<Modulation::Dbpsk>();
}

}  // namespace ultra::phy
