#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "phy/ofdm.hpp"
#include "sync/burst_places.hpp"
#include "tx/band_filter.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::tx {

// Codex on 06ae868b: a band dsp refuses comes back as nothing, in every build, never as empty
// taps. Wideband's flat edge is 117.1875 Hz, so a 120 Hz skirt would reach below 0 Hz.
ULTRA_TEST(aBandTheDesignerRefusesGivesNoTaps) {
    CHECK(!bandFilterTaps(ofdmBand(phy::kWideOfdm, sync::ofdmChirp(phy::kWideOfdm), 120.0))
               .has_value());
    CHECK(bandFilterTaps(ofdmBand(phy::kWideOfdm, sync::ofdmChirp(phy::kWideOfdm), 100.0))
              .has_value());
    CHECK(bandFilterTaps(ofdmBand(phy::kNarrowOfdm, sync::ofdmChirp(phy::kNarrowOfdm), 120.0))
              .has_value());
}

// No taps: the audio as it is, no delay to take out (never an unsigned wrap of the delay).
ULTRA_TEST(noTapsPassTheAudioThrough) {
    const std::vector<float> audio = {0.5F, -0.25F, 0.125F};
    const BandFiltered out = filterBand(audio, {});
    CHECK(out.samples == audio && out.lead == 0);
}

namespace {

// The response by its definition, independent of dsp's checker: H(f) = sum_n h[n] e^{-j 2 pi f (n -
// c) / fs}, real for symmetric taps; summed in double.
double directResponse(const std::vector<float>& taps, double f) {
    const std::size_t centre = taps.size() / 2;
    const auto c = static_cast<double>(centre);
    double sum = 0.0;
    for (std::size_t n = 0; n < taps.size(); ++n)
        sum += static_cast<double>(taps[n]) *
               std::cos(2.0 * std::numbers::pi * f * (static_cast<double>(n) - c) / kSampleRateHz);
    return sum;
}

// The worst deviation over [from, to] at `step` Hz, the ends included.
double worstOver(const std::vector<float>& taps, double from, double to, double step, bool flat) {
    double worst = 0.0;
    for (double f = from;; f = std::min(f + step, to)) {
        const double h = directResponse(taps, f);
        worst = std::max(worst, flat ? std::abs(h - 1.0) : std::abs(h));
        if (f >= to) break;
    }
    return worst;
}

}  // namespace

// Codex on 5c37692c: the bands themselves, computed from the shipped geometries, not from the
// function under test: wideband the outer carriers (bins 3 and 61 of 46.875 Hz, half a bin
// out), at 500 Hz the chirp's sweep (1250-1750 Hz; the carriers, bins 54 to 74 of 23.4375 Hz,
// span 1253.9-1746.1 inside it). A band widened for the chirp's ramps (1150-1850) fails here.
ULTRA_TEST(theOfdmBandsAreTheCarriersAndTheSweep) {
    const BandFilter wide = ofdmBand(phy::kWideOfdm, sync::ofdmChirp(phy::kWideOfdm));
    CHECK(wide.flat_low_hz == 2.5 * 46.875 && wide.flat_high_hz == 61.5 * 46.875);
    CHECK(wide.flat_low_hz == 117.1875 && wide.flat_high_hz == 2882.8125);
    const BandFilter narrow = ofdmBand(phy::kNarrowOfdm, sync::ofdmChirp(phy::kNarrowOfdm));
    CHECK(narrow.flat_low_hz == 1250.0 && narrow.flat_high_hz == 1750.0);
    CHECK(narrow.transition_hz == 50.0 && wide.transition_hz == 50.0);
}

// Codex on e094c995: the wideband design read 60.2 dB on its FFT grid but 59.5 dB at the exact
// stopband edge (17.1875 Hz) and 59.7 dB between bins near 2989.6 Hz. The taps tx returns keep
// 60 dB everywhere, read by the response's own definition: at those frequencies, every 0.05 Hz
// within 60 Hz of each edge, and every 2 Hz across each band; on both geometries; odd and
// symmetric.
ULTRA_TEST(theBandFilterKeepsSixtyDbBetweenItsGridPoints) {
    const double limit = 1e-3;
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const BandFilter band = ofdmBand(g, sync::ofdmChirp(g));
        const std::optional<std::vector<float>> taps = bandFilterTaps(band);
        CHECK(taps.has_value());
        if (!taps) continue;
        bool symmetric = taps->size() % 2 == 1;
        for (std::size_t n = 0; n < taps->size(); ++n)
            symmetric = symmetric && (*taps)[n] == (*taps)[taps->size() - 1 - n];
        CHECK(symmetric);
        const double t = band.transition_hz;
        const double stop_low = band.flat_low_hz - t;
        const double stop_high = band.flat_high_hz + t;
        const double nyquist = kSampleRateHz / 2.0;
        double worst = 0.0;
        for (const double f : {17.1875, 2988.28125, 2989.62, 2991.2109375})
            if (f <= stop_low || f >= stop_high)
                worst = std::max(worst, std::abs(directResponse(*taps, f)));
        worst = std::max({worst,
                          worstOver(*taps, std::max(0.0, stop_low - 60.0), stop_low, 0.05, false),
                          worstOver(*taps, stop_high, stop_high + 60.0, 0.05, false),
                          worstOver(*taps, band.flat_low_hz, band.flat_low_hz + 60.0, 0.05, true),
                          worstOver(*taps, band.flat_high_hz - 60.0, band.flat_high_hz, 0.05, true),
                          worstOver(*taps, 0.0, stop_low, 2.0, false),
                          worstOver(*taps, band.flat_low_hz, band.flat_high_hz, 2.0, true),
                          worstOver(*taps, stop_high, nyquist, 2.0, false)});
        CHECK(worst <= limit);
        // The checker's bound holds what it bounds: never under the sampled worst (Codex on
        // 862073ab), the float FFT's rounding aside.
        CHECK(worst <= bandFilterWorstError(*taps, band) + 1e-7);
    }
}

}  // namespace ultra::tx
