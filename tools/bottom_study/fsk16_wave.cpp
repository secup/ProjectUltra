// The control: v2's 16-FSK modulator and demodulator exactly as production builds them.

#include "phy/fsk16.hpp"
#include "phy/symbol_grid.hpp"
#include "study.hpp"

namespace bs {

namespace {

class Fsk16Wave final : public Waveform {
   public:
    explicit Fsk16Wave(const WaveOptions& o) : options_(o) {}
    std::string name() const override {
        return "16-FSK R1/" + std::to_string(options_.rate_den) +
               (options_.passes > 1 ? " BICM-ID x" + std::to_string(options_.passes) : "");
    }
    std::size_t airBits() const override { return kInfoBits * options_.rate_den; }
    double airtimeS() const override { return airBits() / 4 * 1024.0 / kFs; }
    std::vector<float> modulate(std::span<const std::uint8_t> bits) const override {
        std::vector<float> audio;
        ultra::phy::fsk16Modulate(bits, 1.0, audio);
        return audio;
    }
    DecodeResult receive(const Reception& r, fec::Codec& codec, const Block& block,
                         const Trial&) const override {
        const std::size_t symbols = airBits() / 4;
        ultra::phy::Fsk16Demodulator demod;
        std::vector<float> llrs(airBits());
        const ultra::phy::SymbolGrid grid{.first = r.first, .stride = 1024.0, .count = symbols};
        demod.demodulate(r.analytic, grid, r.cfo_hz, llrs);
        if (options_.passes <= 1) {
            DecodeResult result;
            result.outer = 1;
            result.ok = decodeOnce(codec, llrs, block, {}, &result.iterations);
            return result;
        }
        // Reorder the tone metrics into label order for the generic demapper.
        const ultra::phy::SoftSymbols& soft = demod.symbols();
        std::vector<double> metric(soft.metric.size());
        for (std::size_t g = 0; g < symbols; ++g)
            for (std::size_t h = 0; h < 16; ++h)
                metric[g * 16 + soft.labels[h]] = soft.metric[g * 16 + h];
        return decodeMary(codec, metric, 4, block, options_.passes);
    }

   private:
    WaveOptions options_;
};

}  // namespace

std::unique_ptr<Waveform> makeFsk16(const WaveOptions& options) {
    return std::make_unique<Fsk16Wave>(options);
}

}  // namespace bs
