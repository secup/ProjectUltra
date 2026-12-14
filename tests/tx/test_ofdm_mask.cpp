#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "dsp/fft.hpp"
#include "ofdm_frames.hpp"
#include "phy/ofdm.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::tx {

namespace {

// A key-down's worse neighbour channel over its whole power, dB (SPEC, Channels: 2.8 kHz and
// 500 Hz, centred at 1500 Hz). Each neighbour is as wide as the channel, 50 Hz (a neighbour's IF
// skirt) beyond its edge: at 500 Hz [700, 1200] and [1800, 2300] Hz. Fixed by SPEC, never by
// the TX filter's band (Codex on 571427c3).
double adjacentDbc(std::span<const float> audio, const phy::OfdmGeometry& g) {
    std::size_t length = 1;
    while (length < audio.size())
        length *= 2;
    std::vector<dsp::Complex> z(length);
    std::copy(audio.begin(), audio.end(), z.begin());
    dsp::Fft(length).forward(z);
    const double width = g == phy::kNarrowOfdm ? 500.0 : 2800.0;
    const double low = 1500.0 - width / 2.0 - 50.0;
    const double high = 1500.0 + width / 2.0 + 50.0;
    double below = 0.0;
    double above = 0.0;
    double all = 0.0;
    for (std::size_t k = 1; k < length / 2; ++k) {
        const double hz = static_cast<double>(k) * kSampleRateHz / static_cast<double>(length);
        const auto power = static_cast<double>(std::norm(z[k]));
        all += power;
        if (hz >= low - width && hz <= low) below += power;
        if (hz >= high && hz <= high + width) above += power;
    }
    return 10.0 * std::log10(std::max(below, above) / all);
}

}  // namespace

// The emission mask: a key-down, chirp and clipped frame together, keeps both neighbour channels
// 40 dB down, on both geometries and every modulation. Measured: -43.2 dBc worst at 500 Hz,
// -57.8 wideband (tools/ofdm_peak_probe); the band widened by the chirp's ramps read -30.1.
ULTRA_TEST(aKeyDownKeepsBothNeighboursFortyDbDown) {
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const std::optional<std::vector<float>> taps = bandFilterTaps(ofdmBand(g, ofdmChirp(g)));
        CHECK(taps.has_value());
        if (!taps) continue;
        for (const Modulation m : {Modulation::Qpsk, Modulation::Psk8, Modulation::Qam16,
                                   Modulation::Qam32, Modulation::Qam64}) {
            const BuiltFrame frame = builtFrame(g, m);
            const OfdmKeyDown key_down =
                ofdmKeyDown(frame.tables, frame.air, sync::ChirpOrder::UpDown,
                            {.peak = 0.5, .control = kClip, .taps = *taps});
            CHECK(adjacentDbc(key_down.samples, g) <= -40.0);
        }
    }
}

}  // namespace ultra::tx
