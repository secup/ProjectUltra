#include <algorithm>
#include <complex>
#include <cstddef>
#include <limits>
#include <numbers>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "dsp/fft.hpp"
#include "lts_scene.hpp"
#include "phy/ofdm.hpp"
#include "sync/lts_search.hpp"
#include "sync/lts_window_scan.hpp"

namespace ultra::sync {
namespace {

constexpr std::size_t kBlock = 1024;  // rx's input block

struct Window {
    SampleTime from;
    SampleTime to;
};

bool sameCandidates(const std::vector<LtsCandidate>& a, const std::vector<LtsCandidate>& b) {
    return std::ranges::equal(a, b, [](const LtsCandidate& x, const LtsCandidate& y) {
        return x.origin == y.origin && x.peak == y.peak;
    });
}

// rx's use: the history grows by `first` samples, then a block at a time, the scan advanced on
// all of it each time until it is complete.
std::vector<LtsCandidate> blockByBlock(const LtsSearch& search,
                                       const std::vector<dsp::Complex>& stream, Window window,
                                       std::size_t first) {
    LtsWindowScan scan(search, window.from, window.to);
    std::vector<LtsCandidate> found;
    std::size_t end = std::min(first, stream.size());
    while (!scan.complete()) {
        scan.advance(std::span(stream).first(end), 0, 0.0, found);
        if (end == stream.size()) scan.finish();
        end = std::min(end + kBlock, stream.size());
    }
    return found;
}

// The first block's length that ends a block where the search has decided every peak through
// `peak`: the span's end runs a fixed lag past what it decides.
std::size_t firstBlockDeciding(const LtsSearch& search, const std::vector<dsp::Complex>& stream,
                               SampleTime peak) {
    const auto probe = static_cast<SampleTime>(kBlock) * 8;
    const SampleTime lag =
        probe - search.find(std::span(stream).first(kBlock * 8), 0, 0.0, 0, probe).peaks_through;
    const auto end = static_cast<std::size_t>(peak + lag);
    return end % kBlock == 0 ? kBlock : end % kBlock;
}

// Two LTS pairs built in the analytic domain: each symbol's body is the cells on their carriers,
// so a pair reads 2 at its own start and less one sample off. Zeros elsewhere.
std::vector<dsp::Complex> exactPairs(const phy::OfdmGeometry& g,
                                     const std::vector<SampleTime>& starts, std::size_t size) {
    const std::vector<dsp::Complex> cells = phy::ltsCells(g);
    std::vector<dsp::Complex> body(g.fft_size);
    for (std::size_t m = 0; m < g.fft_size; ++m) {
        std::complex<double> sum{};
        for (std::size_t c = 0; c < g.carriers; ++c) {
            const double turns = static_cast<double>((phy::carrierBin(g, c) * m) % g.fft_size) /
                                 static_cast<double>(g.fft_size);
            sum += std::complex<double>(cells[c]) * std::polar(1.0, 2.0 * std::numbers::pi * turns);
        }
        body[m] = dsp::Complex(sum / static_cast<double>(g.carriers));
    }
    std::vector<dsp::Complex> stream(size);
    for (const SampleTime start : starts) {
        auto at = static_cast<std::size_t>(start);
        for (int symbol = 0; symbol < 2; ++symbol) {
            for (std::size_t m = 0; m < g.cp_samples; ++m)
                stream[at++] = body[g.fft_size - g.cp_samples + m];
            for (const dsp::Complex v : body)
                stream[at++] = v;
        }
    }
    return stream;
}

}  // namespace

// Both paths are in range, but their measured maxima are D + 1 apart (Poor on #357). The raw
// maximum's last possible ghost is still a sample away when a scan with only D reach would close.
ULTRA_TEST(aResolvedPairAtTheDelayLimitSurvivesPeakDisplacement) {
    const LtsSearch search(phy::kWideOfdm, test::kReplyWindow);
    const std::vector<float> frame = test::descriptorAudio(9);
    test::Scene scene{.audio = std::vector<float>(18000, 0.0F), .snr_db = 12.0, .seed = 80};
    test::place(scene.audio, frame, 7600, 0.45F);
    test::place(scene.audio, frame, 7600 + phy::kDesignDelaySamples, 0.636F);
    std::size_t delay = 0;
    const auto stream = test::analyticOf(scene, 0.0, delay);
    const std::size_t f = 7600 + delay;
    const std::size_t p = f + phy::kDesignDelaySamples;
    const auto pair = search.statistic(stream, 0, 0.0);
    CHECK(pair[f - 1] < pair[f] && pair[f] > pair[f + 1]);
    CHECK(pair[p] < pair[p + 1] && pair[p + 1] > pair[p + 2]);
    CHECK(pair[p] >= search.threshold());

    const auto first = static_cast<SampleTime>(f);
    const auto peak = static_cast<SampleTime>(p);
    const auto reach = phy::symbolSamples(phy::kWideOfdm) + phy::kDesignDelaySamples;
    LtsWindowScan scan(search, 0, first);
    std::vector<LtsCandidate> found;
    scan.advance(std::span(stream).first(p + reach + search.pairSamples()), 0, 0.0, found);
    CHECK(!scan.complete() && found.empty());
    scan.advance(stream, 0, 0.0, found);
    CHECK(scan.complete() && found.size() == 1);
    if (found.size() != 1) return;
    const auto& candidate = found.front();
    CHECK(candidate.origin == first && candidate.peak == peak);
    CHECK_NEAR(candidate.statistic, pair[p], 1e-9);
    CHECK(!candidate.at_window_end);
    CHECK(beforeCut(candidate, first + 1) && !beforeCut(candidate, first));
    CHECK(search.find(stream, 0, 0.0, 0, first - 1).candidates.empty());
    CHECK(search.find(stream, 0, 0.0, first + 1, peak + 1).candidates.empty());
    CHECK(sameCandidates(found, search.find(stream, 0, 0.0, first, peak + 1).candidates));
    const auto phase = firstBlockDeciding(search, stream, peak - 1);
    CHECK(sameCandidates(found, blockByBlock(search, stream, {0, first}, phase)));
}

// The late maximum is again D + 1 past the window, this time with no resolved first path.
// Its shoulder may place a stand-in at the actual end, never one at a cut.
ULTRA_TEST(aFadedEndpointNeedsSupportInsideTheWindowBudget) {
    const auto& g = phy::kWideOfdm;
    const LtsSearch search(g, test::kReplyWindow);
    const auto frame = test::descriptorAudio(9);
    const auto lobe = ltsMainLobe(g);
    for (const float gain : {0.0F, 0.04F}) {
        test::Scene scene{.audio = std::vector<float>(18000, 0.0F), .snr_db = 12.0, .seed = 80};
        test::place(scene.audio, frame, 7600, gain);
        test::place(scene.audio, frame, 7600 + phy::kDesignDelaySamples, 0.636F);
        std::size_t delay = 0;
        const auto stream = test::analyticOf(scene, 0.0, delay);
        const std::size_t f = 7600 + delay;
        const std::size_t p = f + phy::kDesignDelaySamples;
        const auto pair = search.statistic(stream, 0, 0.0);
        const auto first = static_cast<SampleTime>(f);
        const auto peak = static_cast<SampleTime>(p);
        const auto open = search.find(stream, 0, 0.0, 0, peak + 1).candidates;
        CHECK(open.size() == 1 && open.front().peak == peak + 1 && open.front().origin == peak + 1);
        CHECK(pair[p] >= search.threshold() && pair[p] < pair[p + 1]);
        const auto phase = firstBlockDeciding(search, stream, peak - 1);
        const auto found = blockByBlock(search, stream, {0, first}, phase);
        CHECK(found.size() == 1);
        if (found.size() != 1) continue;
        const auto& c = found.front();
        CHECK(c.origin == first && c.peak == peak && c.at_window_end);
        CHECK_NEAR(c.statistic, pair[p], 1e-9);
        CHECK(c.raw_peak == peak + 1);
        CHECK(!beforeCut(c, peak + 1) && beforeCut(c, peak + 2));
        for (const auto at : {peak, peak + 1, peak + 2}) {
            LtsWindowScan cut(search, 0, first);
            cut.endBefore(at);
            std::vector<LtsCandidate> kept;
            cut.advance(stream, 0, 0.0, kept);
            CHECK(cut.complete() && kept.size() == (beforeCut(c, at) ? 1U : 0U));
        }
        const auto outside = first - static_cast<SampleTime>(phy::kDesignDelaySamples + lobe + 1);
        CHECK(search.find(stream, 0, 0.0, 0, outside).candidates.empty());
    }
}

// Same displacement, but the only support within D is below the window threshold. Counting
// this maximum at the endpoint would spend a trial outside the W + D false-candidate budget.
ULTRA_TEST(aLateMaximumNeedsFullThresholdSupportInsideTheDelay) {
    const LtsSearch search(phy::kWideOfdm, test::kReplyWindow);
    const auto frame = test::descriptorAudio(9);
    test::Scene scene{.audio = std::vector<float>(18000, 0.0F), .snr_db = -2.45, .seed = 1332};
    test::place(scene.audio, frame, 7600, 0.57F);
    test::place(scene.audio, frame, 7600 + phy::kDesignDelaySamples, 0.636F);
    std::size_t delay = 0;
    const auto stream = test::analyticOf(scene, 0.0, delay);
    const std::size_t f = 7600 + delay;
    const std::size_t p = f + phy::kDesignDelaySamples;
    const auto pair = search.statistic(stream, 0, 0.0);
    CHECK(pair[f] > pair[f + 1] && pair[f + 1] > search.pathThreshold());
    CHECK(pair[p] < search.threshold() && pair[p + 1] > search.threshold());
    const auto first = static_cast<SampleTime>(f);
    CHECK(search.find(stream, 0, 0.0, 0, first).candidates.empty());
    const auto next = search.find(stream, 0, 0.0, 0, first + 1).candidates;
    CHECK(next.size() == 1 && next.front().origin == first + 1 &&
          next.front().peak == static_cast<SampleTime>(p + 1));
}

// Two paths the design delay apart, the later stronger, at each edge of the window: block by
// block at every phase that puts a block's decision at the window's end or the peak, the search
// returns what the whole trace returns (Codex on #357: an origin whose peak lay past the
// window's end was lost between blocks).
ULTRA_TEST(aDelayedStrongerPathAtTheWindowsEdgesIsFoundBlockByBlock) {
    const LtsSearch search(phy::kWideOfdm, test::kReplyWindow);
    const std::vector<float> frame = test::descriptorAudio(9);
    test::Scene scene{.audio = std::vector<float>(40000, 0.0F), .snr_db = 20.0, .seed = 41};
    test::place(scene.audio, frame, 20415, 0.5F);
    test::place(scene.audio, frame, 20415 + phy::kDesignDelaySamples, 0.707F);
    std::size_t delay = 0;
    const std::vector<dsp::Complex> stream = test::analyticOf(scene, 0.0, delay);
    const auto all = static_cast<SampleTime>(stream.size());
    const std::vector<LtsCandidate> whole = search.find(stream, 0, 0.0, 0, all).candidates;
    CHECK(whole.size() == 1);
    if (whole.size() != 1) return;
    const SampleTime o = whole[0].origin;
    const SampleTime p = whole[0].peak;
    CHECK(p - o > 50);  // the peak is the later path's
    const auto d = static_cast<SampleTime>(phy::kDesignDelaySamples);
    for (const Window w : {Window{o - 1000, o}, Window{o - 1000, o - 1}, Window{o, o + 1000},
                           Window{o + 1, o + 1000}}) {
        const std::vector<LtsCandidate> expected =
            search.find(stream, 0, 0.0, w.from, w.to).candidates;
        CHECK(expected.size() == (w.from <= o && o <= w.to ? 1U : 0U));
        for (const SampleTime decided : {w.to - 1, w.to, w.to + d / 2, p - 1, p, p + 1, w.to + d}) {
            const std::size_t first = firstBlockDeciding(search, stream, decided);
            CHECK(sameCandidates(blockByBlock(search, stream, w, first), expected));
        }
    }
}

// A pair above the threshold at its own start only, at starts off every grid of 2 or 4: the search
// reads every start, and a window takes an origin at either end; a peak up to the design delay past
// its end is placed at the end (its first path may have faded), none further, and none past a cut.
ULTRA_TEST(aNarrowPeakIsFoundAtEveryStartAndTheWindowIsInclusive) {
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const std::vector<SampleTime> starts{8001, 20002, 32003};
        const std::vector<dsp::Complex> stream = exactPairs(g, starts, 48000);
        const std::vector<double> pair = LtsSearch(g, 1).statistic(stream, 0, 0.0);
        double peak = 2.0;
        for (const SampleTime s : starts)
            peak = std::min(peak, pair[static_cast<std::size_t>(s)]);
        double others = 0.0;
        for (std::size_t s = 0; s < pair.size(); ++s)
            if (std::ranges::find(starts, static_cast<SampleTime>(s)) == starts.end())
                others = std::max(others, pair[s]);
        CHECK(others < peak);
        // One start's window, the threshold halfway between the peaks and every other start.
        const double between = 0.5 * (peak + others);
        const LtsSearch search(
            g, 1, pairNullTail(g.carriers, between) * (1.0 + phy::kDesignDelaySamples));
        CHECK(search.threshold() > others && search.threshold() < peak);
        const auto all = static_cast<SampleTime>(stream.size());
        const std::vector<LtsCandidate> found = search.find(stream, 0, 0.0, 0, all).candidates;
        CHECK(found.size() == starts.size());
        for (std::size_t i = 0; i < std::min(found.size(), starts.size()); ++i)
            CHECK(found[i].origin == starts[i] && found[i].peak == starts[i]);
        CHECK(sameCandidates(blockByBlock(search, stream, {0, all}, kBlock), found));
        for (const SampleTime s : starts) {
            CHECK(search.find(stream, 0, 0.0, s, s).candidates.size() == 1);
            CHECK(search.find(stream, 0, 0.0, s - 1000, s).candidates.size() == 1);
            CHECK(search.find(stream, 0, 0.0, s + 1, s + 1000).candidates.empty());
            const std::vector<LtsCandidate> late =
                search.find(stream, 0, 0.0, s - 1000, s - 1).candidates;
            CHECK(late.size() == 1 && !late.empty() && late[0].origin == s - 1 &&
                  late[0].peak == s);
            const auto past = static_cast<SampleTime>(phy::kDesignDelaySamples) + 1;
            CHECK(search.find(stream, 0, 0.0, s - 1000, s - past).candidates.empty());
        }
        // A window ended early (a new call from the second pair) keeps the first pair only.
        LtsWindowScan scan(search, 0, all);
        scan.endBefore(starts[1]);
        std::vector<LtsCandidate> before;
        scan.advance(stream, 0, 0.0, before);
        CHECK(scan.complete() && scan.to() == starts[1] - 1);
        CHECK(before.size() == 1 && !before.empty() && before[0].origin == starts[0]);
        // Cut just past a window's end (Codex on 93b65985): the next pair's peak, within the design
        // delay of the end, is the new frame's, not placed at the end.
        LtsWindowScan edge(search, 0, starts[1] - 1);
        edge.endBefore(starts[1]);
        std::vector<LtsCandidate> kept;
        edge.advance(stream, 0, 0.0, kept);
        CHECK(edge.complete() && kept.size() == 1 && !kept.empty() && kept[0].origin == starts[0]);
    }
}

namespace {

// A two-path descriptor at F and F + D: the first path resolved (gain 0.45) or faded below its bar
// (0.13), the stronger 0.636. Each window is scanned with its cuts made before detection, and
// uncut with beforeCut applied to the pending candidates after: both give the same origins.
std::vector<SampleTime> originsCut(float first_gain, SampleTime to,
                                   const std::vector<SampleTime>& cuts) {
    const LtsSearch search(phy::kWideOfdm, test::kReplyWindow);
    test::Scene scene{.audio = std::vector<float>(60000, 0.0F), .snr_db = 25.0, .seed = 47};
    const std::vector<float> frame = test::descriptorAudio(9);
    test::place(scene.audio, frame, 20000, first_gain);
    test::place(scene.audio, frame, 20000 + phy::kDesignDelaySamples, 0.636F);
    std::size_t delay = 0;
    const std::vector<dsp::Complex> stream = test::analyticOf(scene, 0.0, delay);
    const auto f = SampleTime{20000} + static_cast<SampleTime>(delay);
    LtsWindowScan scan(search, 0, f + to);
    LtsWindowScan uncut(search, 0, f + to);
    SampleTime earliest = std::numeric_limits<SampleTime>::max();
    for (const SampleTime at : cuts) {
        scan.endBefore(f + at);
        earliest = std::min(earliest, f + at);
    }
    std::vector<LtsCandidate> found;
    std::vector<LtsCandidate> pending;
    scan.advance(stream, 0, 0.0, found);
    uncut.advance(stream, 0, 0.0, pending);
    std::erase_if(pending, [&](const LtsCandidate& c) { return !beforeCut(c, earliest); });
    std::vector<SampleTime> origins;
    origins.reserve(found.size());
    for (const LtsCandidate& c : found)
        origins.push_back(c.origin - f);
    std::vector<SampleTime> kept;
    kept.reserve(pending.size());
    for (const LtsCandidate& c : pending)
        kept.push_back(c.origin - f);
    CHECK(scan.complete() && origins == kept);
    return origins;
}

}  // namespace

// A cut is a logical boundary (Codex on 93b65985): a resolved origin before it stays however far
// past it the peak lies; the window's end standing in for a faded first path is vetoed once the
// peak reaches the cut; the cut never places an origin; the earliest of repeated cuts holds.
ULTRA_TEST(aCutKeepsResolvedOriginsAndVetoesOnlyTheEndsStandIn) {
    const auto d = static_cast<SampleTime>(phy::kDesignDelaySamples);
    using Origins = std::vector<SampleTime>;
    for (const SampleTime at : {SampleTime{32}, d, d + 1, SampleTime{2048}})
        CHECK(originsCut(0.45F, 1000, {at}) == Origins{0});
    CHECK(originsCut(0.45F, 1000, {0}).empty());
    CHECK(originsCut(0.45F, 1000, {2048, 32}) == Origins{0});
    CHECK(originsCut(0.13F, 0, {}) == Origins{0});
    CHECK(originsCut(0.13F, 0, {1}).empty());
    CHECK(originsCut(0.13F, 0, {d}).empty());
    CHECK(originsCut(0.13F, 0, {d + 1}) == Origins{0});
    CHECK(originsCut(0.13F, 0, {d + 1, 1}).empty());
    CHECK(originsCut(0.13F, 1000, {}) == Origins{d});
    CHECK(originsCut(0.13F, 1000, {32}).empty());
}

}  // namespace ultra::sync
