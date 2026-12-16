// 16-FSK's entry in the robust-modem table (phy/robust.hpp): a constant envelope, read one symbol
// at a time by Fsk16Demodulator.

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "phy/fsk16.hpp"
#include "phy/robust.hpp"

namespace ultra::phy {

namespace {

constexpr auto kBitsPerSymbol = static_cast<std::size_t>(kFsk16BitsPerSymbol);

std::size_t airBits(std::size_t min_air_bits) {
    return (min_air_bits + kBitsPerSymbol - 1) / kBitsPerSymbol * kBitsPerSymbol;
}

std::size_t frameSymbols(std::size_t air_bits) {
    assert(air_bits % kBitsPerSymbol == 0);
    return air_bits / kBitsPerSymbol;
}

std::size_t frameSamples(std::size_t air_bits) {
    return frameSymbols(air_bits) * kRobustSymbolSamples;
}

void modulate(std::span<const std::uint8_t> air, std::size_t air_bits, double amplitude,
              std::vector<float>& audio) {
    assert(air_bits % kBitsPerSymbol == 0);
    fsk16Modulate(airBitsOf(air, air_bits), amplitude, audio);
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
        return demodulator_.demodulate(analytic, grid, frame.cfo_hz, llrs);
    }
    bool reread(std::span<const float> air_posterior, std::span<float> llrs) override {
        return reread_.reread(air_posterior, llrs);
    }
    const SoftSymbols& symbols() const override { return demodulator_.symbols(); }
    // Each symbol is read on its own grid place: nothing past the frame.
    double tailSamples(const RobustFrameRead& /*frame*/) const override { return 0.0; }

   private:
    Fsk16Demodulator demodulator_;
    SymbolReread reread_;
};

std::unique_ptr<RobustReader> makeReader(std::size_t air_bits) {
    return std::make_unique<Reader>(air_bits);
}

}  // namespace

RobustModem fsk16Modem() {
    return {.modulation = Modulation::Fsk16,
            .air_bits = airBits,
            .frame_samples = frameSamples,
            .modulate = modulate,
            .low_hz = fsk16ToneHz(0),
            .high_hz = fsk16ToneHz(kFsk16Tones - 1),
            .shaped = std::nullopt,
            .decode = {.rereads = kBitsPerSymbol > 1, .residual_rule = false},
            .make_reader = makeReader};
}

}  // namespace ultra::phy
