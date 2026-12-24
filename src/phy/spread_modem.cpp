// The spread modem's entry in the robust-modem table (phy/robust.hpp): a constant envelope, read by
// SpreadDemodulator within the spans its frame read gives, and read again on the decoder's
// evidence about the channel.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "base/units.hpp"
#include "phy/robust.hpp"
#include "phy/spread.hpp"

namespace ultra::phy {

namespace {

class Reader final : public RobustReader {
   public:
    Reader(const SpreadGeometry& geometry, std::size_t air_bits)
        : demodulator_(geometry, air_bits) {}
    Reader(const Reader&) = delete;
    Reader& operator=(const Reader&) = delete;
    Reader(Reader&&) = delete;
    Reader& operator=(Reader&&) = delete;
    ~Reader() override = default;

    FrameQuality read(const RobustFrameRead& frame, std::span<const dsp::Complex> analytic,
                      std::span<float> llrs) override {
        return demodulator_.demodulate(frame, analytic, llrs);
    }
    bool reread(std::span<const float> air_posterior, std::span<float> llrs) override {
        return demodulator_.reread(air_posterior, llrs);
    }
    const SoftSymbols& symbols() const override { return demodulator_.symbols(); }
    double tailSamples(const RobustFrameRead& frame) const override {
        return demodulator_.tailSamples(frame);
    }

   private:
    SpreadDemodulator demodulator_;
};

// At namespace scope, so that the lambdas below name it without a capture on every compiler.
template <Band kBand>
constexpr const SpreadGeometry& kGeometryOf = spreadOf(kBand);

// The table's operations at one band's geometry: plain functions, as every entry's.
template <Band kBand>
RobustModem modemOf() {
    return {
        .modulation = Modulation::Spread,
        .air_bits = spreadAirBits,
        .frame_samples =
            [](std::size_t air_bits) { return spreadFrameSamples(kGeometryOf<kBand>, air_bits); },
        .modulate =
            [](std::span<const std::uint8_t> air, std::size_t air_bits, double amplitude,
               std::vector<float>& audio) {
                spreadModulate(kGeometryOf<kBand>, air, air_bits, amplitude, audio);
            },
        .low_hz = kChannelCentreHz - kGeometryOf<kBand>.bandHz() / 2.0,
        .high_hz = kChannelCentreHz + kGeometryOf<kBand>.bandHz() / 2.0,
        .shaped = std::nullopt,
        .decode = {.rereads = true, .residual_rule = false},
        .make_reader = [](std::size_t air_bits) -> std::unique_ptr<RobustReader> {
            return std::make_unique<Reader>(kGeometryOf<kBand>, air_bits);
        }};
}

}  // namespace

RobustModem spreadModem(Band band) {
    return band == Band::Narrow ? modemOf<Band::Narrow>() : modemOf<Band::Wide>();
}

}  // namespace ultra::phy
