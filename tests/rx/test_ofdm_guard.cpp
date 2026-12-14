// The wide prefix's guard budget under the actual no-IF chain (docs/design/phy.md).
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "phy/ofdm_rx.hpp"
#include "sync/burst_places.hpp"
#include "tx/band_filter.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::rx {
namespace {

using Complex = std::complex<double>;
constexpr dsp::AnalyticDesign kDesign{.transition_hz = 100.0, .stopband_db = 60.0};

// A tone through an odd-length filter, with its delay removed.
template <typename T>
Complex gain(const std::vector<T>& taps, double omega) {
    Complex sum = 0.0;
    const double centre = 0.5 * (static_cast<double>(taps.size()) - 1.0);
    for (std::size_t i = 0; i < taps.size(); ++i)
        sum += static_cast<Complex>(taps[i]) *
               std::polar(1.0, -omega * (static_cast<double>(i) - centre));
    return sum;
}

struct Recording {
    std::vector<dsp::Complex> samples;
    std::size_t first;
};

// The simulator takes the real part of the first analytic filter at zero dial offset.
Recording record(std::span<const float> audio, std::span<const float> band) {
    tx::BandFiltered filtered = tx::filterBand(audio, band);
    dsp::AnalyticFilter sender(kDesign, kSampleRateHz);
    dsp::AnalyticFilter receiver(kDesign, kSampleRateHz);
    const std::size_t delay = sender.delaySamples() + receiver.delaySamples();
    filtered.samples.resize(filtered.samples.size() + delay, 0.0F);
    std::vector<dsp::Complex> signal(filtered.samples.size());
    sender.process(filtered.samples, signal);
    for (std::size_t i = 0; i < signal.size(); ++i)
        filtered.samples[i] = signal[i].real();
    receiver.process(filtered.samples, signal);
    return {.samples = std::move(signal), .first = filtered.lead + delay};
}

// Excite a single quadrature on one CP'd symbol. Its leakage into every other window
// accounts by translation for all the neighbours leaking into a continuously sent symbol.
double error(phy::OfdmFrontEnd& front, const Recording& recording, const phy::OfdmCells& ideal,
             std::size_t advance) {
    const phy::OfdmGeometry& g = front.geometry();
    const phy::OfdmGridRead grid{.first = static_cast<double>(recording.first),
                                 .stride = static_cast<double>(phy::symbolSamples(g)),
                                 .cfo_hz = 0.0,
                                 .backoff = static_cast<double>(advance)};
    phy::OfdmCells heard;
    front.read(grid, recording.samples, ideal.symbols(), heard);
    double sum = 0.0;
    for (std::size_t i = 0; i < ideal.y.size(); ++i)
        sum += std::norm(static_cast<Complex>(heard.y[i] - ideal.y[i]));
    return sum;
}

}  // namespace

ULTRA_TEST(theWideGuardBoundsLeakageAtBothEndsOfTheDesignDelay) {
    const auto& g = phy::kWideOfdm;
    constexpr std::size_t kGuard = phy::centredAdvance(phy::kWideOfdm);
    const auto band = tx::bandFilterTaps(tx::ofdmBand(g, sync::ofdmChirp(g)));
    CHECK(band.has_value());
    if (!band) return;
    const auto analytic = dsp::analyticTaps(kDesign, kSampleRateHz);
    const std::size_t stride = phy::symbolSamples(g);
    const std::size_t radius = band->size() / 2 + 2 * (analytic.size() / 2);
    const std::size_t neighbours = (radius + stride - 1) / stride;
    const std::size_t count = 2 * neighbours + 1;
    phy::OfdmFrontEnd front(g);
    std::vector<float> audio(count * stride, 0.0F);
    phy::OfdmCells ideal{.carriers = g.carriers,
                         .y = std::vector<dsp::Complex>(count * g.carriers),
                         .heard = std::vector<std::uint8_t>(count)};
    double early = 0.0;
    double late = 0.0;
    double reference = 0.0;
    // Independent QPSK quadratures have equal variance and zero cross terms. Summing
    // squared basis errors gives their exact mean power ratio, with no random seed.
    for (std::size_t k = 0; k < g.carriers; ++k) {
        const double w = 2.0 * std::numbers::pi * static_cast<double>(phy::carrierBin(g, k)) /
                         static_cast<double>(g.fft_size);
        const Complex response = gain(*band, w) * gain(analytic, w);
        for (const Complex z : {Complex{1, 0}, Complex{0, 1}}) {
            for (std::size_t n = 0; n < stride; ++n) {
                const double t = static_cast<double>(n) - static_cast<double>(g.cp_samples);
                audio[neighbours * stride + n] =
                    static_cast<float>((z * std::polar(1.0, w * t)).real());
            }
            const Recording recording = record(audio, *band);
            auto& cell = ideal.y[neighbours * g.carriers + k];
            cell =
                static_cast<dsp::Complex>(z * response * (0.5 * static_cast<double>(g.fft_size)));
            reference += std::norm(static_cast<Complex>(cell));
            early += error(front, recording, ideal, kGuard);
            late += error(front, recording, ideal, g.cp_samples - kGuard);
            cell = {};
        }
    }
    // Both edges round to the same hundredth of a dB in the guard budget.
    CHECK_NEAR(dbFromPowerRatio(early / reference), -35.30, 0.005);
    CHECK_NEAR(dbFromPowerRatio(late / reference), -35.30, 0.005);
}

}  // namespace ultra::rx
