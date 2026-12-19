#include "sync/lts_search.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <map>
#include <mutex>
#include <numbers>
#include <stdexcept>
#include <utility>

#include "base/units.hpp"

namespace ultra::sync {
namespace {

using Cd = std::complex<double>;

// Simpson's rule over [a, b] with n (even) intervals: the pair's law is smooth, and 20,000
// intervals hold its tail to about 1e-12 relative at the thresholds in use.
template <typename F>
double simpson(F&& f, double a, double b, std::size_t n = 20000) {
    if (!(b > a)) return 0.0;
    const double h = (b - a) / static_cast<double>(n);
    double sum = f(a) + f(b);
    for (std::size_t i = 1; i < n; ++i)
        sum += (i % 2 == 1 ? 4.0 : 2.0) * f(a + h * static_cast<double>(i));
    return sum * h / 3.0;
}

// The body's cyclic autocorrelation power at lag tau, relative to lag 0: the response of one
// symbol's rho^2 to one path, tau samples off.
double cyclicResponse(const phy::OfdmGeometry& geometry, std::size_t tau) {
    Cd sum{};
    for (std::size_t c = 0; c < geometry.carriers; ++c) {
        const double turns = static_cast<double>(phy::carrierBin(geometry, c) * tau) /
                             static_cast<double>(geometry.fft_size);
        sum += std::polar(1.0, 2.0 * std::numbers::pi * turns);
    }
    const double k = static_cast<double>(geometry.carriers);
    return std::norm(sum) / (k * k);
}

// The span moved down by the CFO, on the stream's absolute sample count.
std::vector<Cd> derotated(std::span<const dsp::Complex> stream, SampleTime offset, double cfo_hz) {
    std::vector<Cd> y(stream.size());
    const double step = -2.0 * std::numbers::pi * cfo_hz / kSampleRateHz;
    for (std::size_t m = 0; m < stream.size(); ++m) {
        const double phase = step * static_cast<double>(offset + static_cast<SampleTime>(m));
        y[m] = Cd(stream[m].real(), stream[m].imag()) * std::polar(1.0, phase);
    }
    return y;
}

// The bodies' carrier bins are slid one sample at a time and computed afresh every this many
// starts, so rounding never accumulates over a window.
constexpr std::size_t kFreshEvery = 1024;

struct Cluster {
    std::size_t first;
    std::size_t last;
    std::size_t peak;
};

// Runs of starts at or above the threshold, merged across gaps up to the design delay (one
// arrival's paths), each with its strongest start.
std::vector<Cluster> clustersOf(std::span<const double> pair, double threshold) {
    std::vector<Cluster> clusters;
    for (std::size_t s = 0; s < pair.size(); ++s) {
        if (pair[s] < threshold) continue;
        if (!clusters.empty() && s - clusters.back().last <= phy::kDesignDelaySamples) {
            Cluster& c = clusters.back();
            c.last = s;
            if (pair[s] > pair[c.peak]) c.peak = s;
        } else {
            clusters.push_back({.first = s, .last = s, .peak = s});
        }
    }
    return clusters;
}

// A pair one symbol early or late matches one LTS symbol of the true pair, so it reads about half
// the true start's statistic: a cluster with a stronger one within a symbol and the design delay
// is that ghost and is dropped (ties keep the earlier).
std::vector<Cluster> withoutGhosts(std::span<const double> pair, std::vector<Cluster> clusters,
                                   std::size_t reach) {
    std::vector<Cluster> kept;
    for (const Cluster& c : clusters) {
        const bool ghost = std::any_of(clusters.begin(), clusters.end(), [&](const Cluster& o) {
            const std::size_t apart = o.peak > c.peak ? o.peak - c.peak : c.peak - o.peak;
            const bool stronger =
                pair[o.peak] > pair[c.peak] || (pair[o.peak] == pair[c.peak] && o.peak < c.peak);
            return o.peak != c.peak && apart <= reach && stronger;
        });
        if (!ghost) kept.push_back(c);
    }
    return kept;
}

}  // namespace

double symbolNullTail(std::size_t degrees, double x) {
    assert(degrees >= 2);
    if (x <= 0.0) return 1.0;
    if (x >= 1.0) return 0.0;
    return std::pow(1.0 - x, static_cast<double>(degrees - 1));
}

double pairNullTail(std::size_t degrees, double x) {
    assert(degrees >= 2);
    if (x <= 0.0) return 1.0;
    if (x >= 2.0) return 0.0;
    const double m = static_cast<double>(degrees - 1);
    // P(U + V > x) = integral of U's density times P(V > x - u); u past x always passes.
    const auto joint = [&](double u) {
        return m * std::pow(1.0 - u, m - 1.0) * symbolNullTail(degrees, x - u);
    };
    if (x <= 1.0) return symbolNullTail(degrees, x) + simpson(joint, 0.0, x);
    return simpson(joint, x - 1.0, 1.0);
}

double pairThreshold(std::size_t degrees, double tail) {
    if (!(tail > 0.0 && tail < 1.0)) throw std::invalid_argument("pairThreshold: tail in (0, 1)");
    double low = 0.0;
    double high = 2.0;
    for (int i = 0; i < 60; ++i) {
        const double mid = 0.5 * (low + high);
        (pairNullTail(degrees, mid) > tail ? low : high) = mid;
    }
    return high;
}

namespace {

// A station uses a few thresholds (two per geometry and window), each the same every call: computed
// once per process, so a new expectation builds its search in microseconds (Codex on #360).
double knownThreshold(std::size_t degrees, double tail) {
    static std::mutex lock;
    static std::map<std::pair<std::size_t, double>, double> known;
    const std::scoped_lock hold(lock);
    const auto [it, fresh] = known.try_emplace({degrees, tail}, 0.0);
    if (fresh) it->second = pairThreshold(degrees, tail);
    return it->second;
}

}  // namespace

LtsSearch::LtsSearch(const phy::OfdmGeometry& geometry, std::size_t window_starts,
                     double false_per_window)
    : geometry_(geometry) {
    if (!(false_per_window > 0.0 && false_per_window < 1.0) || window_starts == 0)
        throw std::invalid_argument("LtsSearch: a window and a false rate in (0, 1)");
    const std::vector<dsp::Complex> cells = phy::ltsCells(geometry);
    const double n = static_cast<double>(geometry.fft_size);
    for (std::size_t c = 0; c < geometry.carriers; ++c) {
        cells_.emplace_back(cells[c].real(), cells[c].imag());
        const double bin = static_cast<double>(phy::carrierBin(geometry, c));
        slide_.push_back(std::polar(1.0, 2.0 * std::numbers::pi * bin / n));
    }
    // A union bound over every peak time that can place an origin in the window: no independence
    // between neighbouring starts is assumed (Codex on #357). An earlier path is sought over the
    // design delay's starts.
    const std::size_t peaks = window_starts + phy::kDesignDelaySamples;
    threshold_ = knownThreshold(degrees(), false_per_window / static_cast<double>(peaks));
    path_threshold_ =
        knownThreshold(degrees(), false_per_window / static_cast<double>(phy::kDesignDelaySamples));
    main_lobe_ = ltsMainLobe(geometry);
    sidelobe_ = 0.0;
    for (std::size_t tau = main_lobe_; tau <= phy::kDesignDelaySamples; ++tau)
        sidelobe_ = std::max(sidelobe_, cyclicResponse(geometry, tau));
}

// The carriers' bins of the body at start u, computed directly.
void LtsSearch::freshBins(std::span<const std::complex<double>> y, std::size_t u,
                          std::vector<std::complex<double>>& bins) const {
    for (std::size_t c = 0; c < cells_.size(); ++c) {
        const std::complex<double> step = std::conj(slide_[c]);
        std::complex<double> phasor{1.0, 0.0};
        std::complex<double> sum{};
        for (std::size_t m = 0; m < geometry_.fft_size; ++m) {
            sum += y[u + m] * phasor;
            phasor *= step;
        }
        bins[c] = sum;
    }
}

// One symbol's rho^2 at every body start: its carriers' bins against the LTS cells, over their
// own energy, so white noise gives exactly Beta(1, N - 1) and nothing outside the bins counts.
// A body with no nonzero sample (the station's own key-down) reads 0 (SPEC, Own transmission).
std::vector<double> LtsSearch::bodyRho2(std::span<const dsp::Complex> stream,
                                        std::span<const std::complex<double>> y) const {
    const std::size_t body = geometry_.fft_size;
    std::vector<std::size_t> heard(stream.size() + 1, 0);
    for (std::size_t i = 0; i < stream.size(); ++i)
        heard[i + 1] = heard[i] + (stream[i] == dsp::Complex{} ? 0 : 1);
    std::vector<std::complex<double>> bins(cells_.size());
    std::vector<double> rho2(stream.size() - body + 1);
    const double carriers = static_cast<double>(cells_.size());
    for (std::size_t u = 0; u < rho2.size(); ++u) {
        if (u % kFreshEvery == 0) {
            freshBins(y, u, bins);
        } else {
            for (std::size_t c = 0; c < bins.size(); ++c)
                bins[c] = (bins[c] - y[u - 1] + y[u - 1 + body]) * slide_[c];
        }
        std::complex<double> match{};
        double energy = 0.0;
        for (std::size_t c = 0; c < bins.size(); ++c) {
            match += bins[c] * std::conj(cells_[c]);
            energy += std::norm(bins[c]);
        }
        const bool silent = heard[u + body] == heard[u];
        rho2[u] =
            energy > 0.0 && !silent ? std::min(1.0, std::norm(match) / (carriers * energy)) : 0.0;
    }
    return rho2;
}

std::vector<double> LtsSearch::statistic(std::span<const dsp::Complex> stream, SampleTime offset,
                                         double cfo_hz) const {
    if (stream.size() < pairSamples()) return {};
    const std::vector<double> rho2 = bodyRho2(stream, derotated(stream, offset, cfo_hz));
    const std::size_t symbol = phy::symbolSamples(geometry_);
    const std::size_t cp = geometry_.cp_samples;
    std::vector<double> pair(stream.size() - pairSamples() + 1);
    for (std::size_t s = 0; s < pair.size(); ++s)
        pair[s] = rho2[s + cp] + rho2[s + symbol + cp];
    return pair;
}

// The earliest significant path in the design delay before the strongest peak, moved to its
// lobe's top. A lobe already falling at the left edge can have its top just outside the span.
std::size_t LtsSearch::firstArrival(std::span<const double> pair, std::size_t peak) const {
    const std::size_t low = peak > phy::kDesignDelaySamples ? peak - phy::kDesignDelaySamples : 0;
    const double bar = std::max(path_threshold_, sidelobe_ * pair[peak]);
    std::size_t first = peak;
    for (std::size_t s = low; s < peak; ++s)
        if (pair[s] >= bar) {
            first = s;
            break;
        }
    std::size_t top = first;
    for (std::size_t s = first; s <= std::min(first + main_lobe_, peak); ++s)
        if (pair[s] > pair[top]) top = s;
    return top;
}

// D bounds path delays, not the separation of measured maxima. The late lobe must pass the
// window threshold at the last admissible start and rise from there to the raw maximum. Never
// follow a shoulder as far as the first null or across a valley.
std::optional<std::size_t> LtsSearch::supportedPeak(std::span<const double> pair, std::size_t raw,
                                                    std::size_t excess) const {
    const auto supported = [&](std::size_t s) {
        return raw - s < main_lobe_ && pair[s] >= threshold_ && pair[s] < pair[s + 1];
    };
    if (excess > raw || excess >= main_lobe_) return std::nullopt;
    const std::size_t last = raw - excess;
    for (std::size_t i = raw; i > last; --i)
        if (!supported(i - 1)) return std::nullopt;

    // When a resolved early lobe is clipped at the left edge, its own top can constrain the
    // peak further even inside a window. Require the same late-lobe support at that top + D.
    constexpr std::size_t kDelay = phy::kDesignDelaySamples;
    if (last <= kDelay || firstArrival(pair, last) != last - kDelay) return last;
    std::size_t peak = last;
    while (peak > kDelay && pair[peak - kDelay - 1] > pair[peak - kDelay]) {
        if (!supported(peak - 1)) return last;
        --peak;
    }
    return peak;
}

bool beforeCut(const LtsCandidate& candidate, SampleTime at) {
    return candidate.origin < at && !(candidate.at_window_end && candidate.raw_peak >= at);
}

LtsFind LtsSearch::find(std::span<const dsp::Complex> stream, SampleTime offset, double cfo_hz,
                        SampleTime from, SampleTime to) const {
    const std::vector<double> pair = statistic(stream, offset, cfo_hz);
    const std::size_t reach = phy::symbolSamples(geometry_) + phy::kDesignDelaySamples;
    LtsFind out{.candidates = {}, .peaks_through = std::min(from, offset) - 1};
    const std::size_t lookahead = main_lobe_ - 1;
    if (pair.size() <= reach + lookahead) return out;
    const std::size_t decided = pair.size() - 1 - reach - lookahead;
    out.peaks_through = offset + static_cast<SampleTime>(decided);
    for (const Cluster& c : withoutGhosts(pair, clustersOf(pair, threshold_), reach)) {
        if (c.peak > decided + lookahead) continue;
        const SampleTime raw = offset + static_cast<SampleTime>(c.peak);
        const SampleTime past = raw - to;
        constexpr auto kDelay = static_cast<SampleTime>(phy::kDesignDelaySamples);
        const auto excess = past > kDelay ? static_cast<std::size_t>(past - kDelay) : 0;
        const auto supported = supportedPeak(pair, c.peak, excess);
        if (!supported || *supported > decided) continue;
        const SampleTime peak = offset + static_cast<SampleTime>(*supported);
        SampleTime origin = offset + static_cast<SampleTime>(firstArrival(pair, *supported));
        // A distinct first path after the last legal start rules out moving the late lobe
        // back into this window. Only an unresolved path needs the endpoint as a stand-in.
        if (excess > 0 && origin > to && origin < peak) continue;
        // A peak up to the design delay past the window's last start whose earlier path faded
        // below its bar arrived by that start: its first arrival lies in [peak - D, to]. The read
        // at `to` is exact for a first arrival there and never later than the peak otherwise;
        // sync.md bounds when an earlier faded path is read too late. The threshold already
        // counts these peaks.
        const bool at_end = origin > to && peak - to <= kDelay;
        if (at_end) origin = to;
        if (origin < from || origin > to) continue;
        out.candidates.push_back({.origin = origin,
                                  .peak = peak,
                                  .statistic = pair[*supported],
                                  .at_window_end = at_end,
                                  .raw_peak = raw});
    }
    return out;
}

}  // namespace ultra::sync
