#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <span>
#include <vector>

#include "check.hpp"
#include "ofdm_frames.hpp"
#include "phy/ofdm.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::tx {

namespace {

using Wide = std::complex<double>;

// The DFT of a symbol's body at each carrier's bin, in double (X_k = sum_n x[n] e^{-j 2 pi k n /
// N}): phy's cells as the FFT sees them, independent of dsp's FFT.
std::vector<Wide> cellsOf(const phy::OfdmGeometry& g, std::span<const float> body) {
    std::vector<Wide> cells(g.carriers);
    const auto n_fft = static_cast<double>(g.fft_size);
    for (std::size_t c = 0; c < g.carriers; ++c) {
        const auto bin = static_cast<double>(phy::carrierBin(g, c));
        for (std::size_t n = 0; n < g.fft_size; ++n)
            cells[c] +=
                static_cast<double>(body[n]) *
                std::polar(1.0, -2.0 * std::numbers::pi * bin * static_cast<double>(n) / n_fft);
    }
    return cells;
}

// The analytic signal of `cells` (1/N sum_k cells_k e^{j 2 pi k n / N}, the carriers alone).
std::vector<Wide> analyticOf(const phy::OfdmGeometry& g, const std::vector<Wide>& cells) {
    std::vector<Wide> out(g.fft_size);
    const auto n_fft = static_cast<double>(g.fft_size);
    for (std::size_t c = 0; c < g.carriers; ++c) {
        const auto bin = static_cast<double>(phy::carrierBin(g, c));
        for (std::size_t n = 0; n < g.fft_size; ++n)
            out[n] += cells[c] * std::polar(1.0 / n_fft, 2.0 * std::numbers::pi * bin *
                                                             static_cast<double>(n) / n_fft);
    }
    return out;
}

// The clip's one pass by its definition (tx.md), in double: the analytic body (twice phy's cells)
// limited radially at clip_ratio x its RMS, its carriers read back, the known cells restored, the
// data cells (gain) scaled by sum|W|^2 / sum(conj(W) Y). Returns the processed real body and how
// far the analytic peak stood above the clipping level (> 1: the clip acts).
struct ClipReference {
    std::vector<double> body;
    double excess;
};

ClipReference clipOnce(const BuiltFrame& frame, std::size_t d, bool gain) {
    const phy::OfdmGeometry& g = frame.tables.shape.geometry;
    const std::size_t start = (phy::kLtsSymbols + d) * phy::symbolSamples(g) + g.cp_samples;
    std::vector<Wide> wanted = cellsOf(g, std::span(frame.samples).subspan(start, g.fft_size));
    for (Wide& w : wanted)
        w *= 2.0;
    std::vector<Wide> a = analyticOf(g, wanted);
    double power = 0.0;
    double peak = 0.0;
    for (const Wide& z : a) {
        power += std::norm(z);
        peak = std::max(peak, std::abs(z));
    }
    const double level = kClip.clip_ratio * std::sqrt(power / static_cast<double>(a.size()));
    for (std::size_t n = 0; n < a.size(); ++n) {
        const double m = std::abs(a[n]);
        if (m > level) a[n] *= level / m;
    }
    std::vector<Wide> y(g.carriers);
    const auto n_fft = static_cast<double>(g.fft_size);
    for (std::size_t c = 0; c < g.carriers; ++c) {
        const auto bin = static_cast<double>(phy::carrierBin(g, c));
        for (std::size_t n = 0; n < g.fft_size; ++n)
            y[c] += a[n] *
                    std::polar(1.0, -2.0 * std::numbers::pi * bin * static_cast<double>(n) / n_fft);
    }
    Wide cross;
    double data_power = 0.0;
    for (std::size_t c = 0; c < g.carriers; ++c) {
        if (frame.tables.roles[d * g.carriers + c] < 0) {
            y[c] = wanted[c];
            continue;
        }
        cross += std::conj(wanted[c]) * y[c];
        data_power += std::norm(wanted[c]);
    }
    for (std::size_t c = 0; c < g.carriers && gain; ++c)
        if (frame.tables.roles[d * g.carriers + c] >= 0) y[c] *= data_power / cross;
    const std::vector<Wide> out = analyticOf(g, y);
    ClipReference ref{.body = std::vector<double>(g.fft_size), .excess = peak / level};
    for (std::size_t n = 0; n < g.fft_size; ++n)
        ref.body[n] = out[n].real();
    return ref;
}

// The data symbol of the highest crest (analytic peak over RMS), by the same direct sums.
std::size_t highestCrest(const BuiltFrame& frame) {
    const phy::OfdmGeometry& g = frame.tables.shape.geometry;
    std::size_t best = 0;
    double best_crest = 0.0;
    for (std::size_t d = 0, symbols = phy::dataSymbols(frame.tables.shape); d < symbols; ++d) {
        const std::size_t start = (phy::kLtsSymbols + d) * phy::symbolSamples(g) + g.cp_samples;
        const std::vector<Wide> a =
            analyticOf(g, cellsOf(g, std::span(frame.samples).subspan(start, g.fft_size)));
        double power = 0.0;
        double peak = 0.0;
        for (const Wide& z : a) {
            power += std::norm(z);
            peak = std::max(peak, std::abs(z));
        }
        const double crest = peak / std::sqrt(power / static_cast<double>(a.size()));
        if (crest > best_crest) {
            best_crest = crest;
            best = d;
        }
    }
    return best;
}

}  // namespace

// Codex on 862073ab: one pass against an independent reference. On the highest-crest data symbol
// of each geometry, whose peak provably exceeds the clipping level, controlOfdmPeaks' body (one
// pass, gain on and off) equals the pass by its definition in double (clipOnce) within float's
// floor, while the clip moved it far more than that: a limiter that did nothing would fail.
ULTRA_TEST(onePassMatchesTheClipByItsDefinition) {
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const BuiltFrame frame = builtFrame(g, Modulation::Qam16);
        const std::size_t d = highestCrest(frame);
        const std::size_t start = (phy::kLtsSymbols + d) * phy::symbolSamples(g) + g.cp_samples;
        for (const bool gain : {true, false}) {
            const ClipReference ref = clipOnce(frame, d, gain);
            CHECK(ref.excess > 1.05);
            const OfdmPeakControl one{
                .clip_ratio = kClip.clip_ratio, .iterations = 1, .unit_data_gain = gain};
            const std::vector<float> out = controlOfdmPeaks(frame.tables, frame.samples, one);
            double rms = 0.0;
            double error = 0.0;
            double moved = 0.0;
            for (std::size_t n = 0; n < g.fft_size; ++n) {
                const auto x = static_cast<double>(frame.samples[start + n]);
                rms += x * x;
                error =
                    std::max(error, std::abs(static_cast<double>(out[start + n]) - ref.body[n]));
                moved = std::max(moved, std::abs(ref.body[n] - x));
            }
            rms = std::sqrt(rms / static_cast<double>(g.fft_size));
            CHECK(error < 1e-4 * rms);
            CHECK(moved > 1e-2 * rms);
        }
    }
}

}  // namespace ultra::tx
