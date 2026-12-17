// The spread modem's entry in the robust-modem table (phy/robust.hpp): a constant envelope, read by
// SpreadDemodulator within the spans its frame read gives, and read again on the decoder's
// evidence about the channel.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>

#include "base/units.hpp"
#include "phy/robust.hpp"
#include "phy/spread.hpp"

namespace ultra::phy {

namespace {

// The spread read of a robust frame read: the same place and spans. It searches its residual CFO
// within cfo_span_hz itself, so the residual rule has no part in it.
SpreadRead spreadReadOf(const RobustFrameRead& frame) {
    return {.first = frame.first,
            .cfo_hz = frame.cfo_hz,
            .stride = frame.stride,
            .timing_span_samples = frame.timing_span_samples,
            .cfo_span_hz = frame.cfo_span_hz,
            .drift_span_ppm = frame.drift_span_ppm};
}

class Reader final : public RobustReader {
   public:
    explicit Reader(std::size_t air_bits) : demodulator_(air_bits) {}
    Reader(const Reader&) = delete;
    Reader& operator=(const Reader&) = delete;
    Reader(Reader&&) = delete;
    Reader& operator=(Reader&&) = delete;
    ~Reader() override = default;

    FrameQuality read(const RobustFrameRead& frame, std::span<const dsp::Complex> analytic,
                      std::span<float> llrs) override {
        return demodulator_.demodulate(spreadReadOf(frame), analytic, llrs);
    }
    bool reread(std::span<const float> air_posterior, std::span<float> llrs) override {
        return demodulator_.reread(air_posterior, llrs);
    }
    const SoftSymbols& symbols() const override { return demodulator_.symbols(); }
    double tailSamples(const RobustFrameRead& frame) const override {
        return demodulator_.tailSamples(spreadReadOf(frame));
    }

   private:
    SpreadDemodulator demodulator_;
};

std::unique_ptr<RobustReader> makeReader(std::size_t air_bits) {
    return std::make_unique<Reader>(air_bits);
}

}  // namespace

RobustModem spreadModem() {
    return {.modulation = Modulation::Spread,
            .air_bits = spreadAirBits,
            .frame_samples = spreadFrameSamples,
            .modulate = spreadModulate,
            .low_hz = kChannelCentreHz - kSpreadBandHz / 2.0,
            .high_hz = kChannelCentreHz + kSpreadBandHz / 2.0,
            .shaped = std::nullopt,
            .decode = {.rereads = true, .residual_rule = false},
            .make_reader = makeReader};
}

}  // namespace ultra::phy
