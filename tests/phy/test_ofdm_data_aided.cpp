// The data-aided channel estimate (docs/design/phy.md, Data-aided estimate): data cells a decode
// knows, observed as pilots are, each cell's own observation left out of its own estimate.

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <span>
#include <vector>

#include "check.hpp"
#include "ofdm_estimate_fixture.hpp"
#include "ofdm_sent.hpp"
#include "ofdm_trial.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"

namespace ultra::phy {

namespace {

using test::Case;
using test::kOfdmCases;
using test::Trial;

constexpr int kFrames = 6;

// The frame's data cells as sent, each its symbol and `variance`, in the tables' data cell order.
std::vector<DataSymbol> sentData(const OfdmTables& tables, const Trial& trial, float variance) {
    const std::size_t carriers = tables.shape.geometry.carriers;
    std::vector<DataSymbol> data;
    for (std::size_t i = 0; i < tables.roles.size(); ++i) {
        const std::int32_t role = tables.roles[i];
        if (role < 0) continue;
        if (data.size() <= static_cast<std::size_t>(role))
            data.resize(static_cast<std::size_t>(role) + 1);
        data[static_cast<std::size_t>(role)] = {
            .mean = test::sentCell(tables, trial.air, kLtsSymbols + i / carriers, i % carriers),
            .variance = variance};
    }
    return data;
}

struct Frame {
    OfdmCells cells;
    LtsReading lts;
    std::vector<double> noise;
};

Frame frameOf(const OfdmTables& tables, const Case& c, const Trial& trial) {
    const OfdmGeometry& g = tables.shape.geometry;
    OfdmFrontEnd front_end(g);
    Frame f;
    front_end.read(trial.grid, trial.analytic, kLtsSymbols + dataSymbols(tables.shape), f.cells);
    f.lts = readLts(f.cells, tables.lts, trial.grid.stride);
    f.noise.assign(g.carriers, test::noiseReading(g, c, trial.noise_per_bin));
    return f;
}

ChannelEstimate estimate(const OfdmTables& tables, const Case& c, const Trial& trial,
                         const Frame& f, std::span<const DataSymbol> data) {
    ChannelEstimate out;
    CHECK(estimateChannel(tables, f.cells,
                          {.lts = &f.lts,
                           .noise = f.noise,
                           .prior = c.prior,
                           .stride = trial.grid.stride,
                           .data = data},
                          out));
    return out;
}

struct Errors {
    test::Score pilots;
    test::Score known;
    test::Score vague;  // every symbol right but stated with a variance of 100
};

Errors errorsOn(const OfdmGeometry& g, const Case& c, double snr_db) {
    const OfdmTables tables = test::qpskTables(g);
    const double backoff = test::backoffFor(g, c);
    const auto factor = test::readFactor(tables, backoff);
    Errors e;
    for (int frame = 1; frame <= kFrames; ++frame) {
        const Trial trial =
            test::runTrial(tables, c, snr_db, backoff, 700 + static_cast<std::uint64_t>(frame));
        const Frame f = frameOf(tables, c, trial);
        test::addFrame(estimate(tables, c, trial, f, {}), trial, factor, e.pilots);
        const std::vector<DataSymbol> known = sentData(tables, trial, 0.0F);
        test::addFrame(estimate(tables, c, trial, f, known), trial, factor, e.known);
        const std::vector<DataSymbol> vague = sentData(tables, trial, 100.0F);
        test::addFrame(estimate(tables, c, trial, f, vague), trial, factor, e.vague);
    }
    return e;
}

}  // namespace

// Known data cells observe the channel at every cell: the estimate's error falls below the
// pilots' alone on a fading channel, the more the faster it fades (measured at 10 dB: 0.75 x on
// ITU Good, 0.53 x on Moderate), and still says what it is (its predicted error within 1 dB of
// its true error, noise included). A symbol stated with a large variance adds nearly nothing: its
// observation's noise (N + P var) / |m|^2 weighs it out, and the information ranking keeps the
// pilots in each cell's budget (ranked by correlation alone, such symbols crowded them out and
// the error rose 4x), so the error stays near the pilots'.
ULTRA_TEST(knownDataCellsLowerTheEstimateErrorAndSayBy) {
    for (const Case& c : {kOfdmCases[1], kOfdmCases[2]}) {
        const OfdmGeometry& g = kWideOfdm;
        const Errors e = errorsOn(g, c, 10.0);
        const double pilots = e.pilots.true_error / e.pilots.cells;
        const double known = e.known.true_error / e.known.cells;
        const double vague = e.vague.true_error / e.vague.cells;
        const double predicted = e.known.predicted_error / e.known.cells;
        const double reading = test::noiseReading(g, c, 1.0);
        std::printf("data-aided %s 10 dB: pilots %.4f, known %.4f (predicted %.4f), vague %.4f\n",
                    c.name, pilots, known, predicted, vague);
        CHECK(known < 0.85 * pilots);
        CHECK(std::abs(10.0 * std::log10((reading + predicted) / (reading + known))) < 1.0);
        CHECK(vague > 0.8 * pilots && vague < 1.2 * pilots);
    }
}

// A wrong symbol never confirms itself: one data cell in 20 is given, a wrong symbol (the right
// one turned a quarter turn, another QPSK point) stated as known, and every other data cell is
// left unknown (mean 0). Each cell's estimate leaves its own observation out, so only the other
// given cells (far away) move its equalised value toward its wrong symbol: 2.8 % of the way from
// the pilots' value alone, on ITU Poor at 25 dB. With its own observation in, the cell's nearest
// and cleanest, it moved 15.5 % of the way, enough to make a re-decode's LLRs trust the wrong
// symbol.
ULTRA_TEST(aWrongDataSymbolDoesNotConfirmItself) {
    const Case& c = kOfdmCases[3];
    const OfdmTables tables = test::qpskTables(kWideOfdm);
    const std::size_t carriers = tables.shape.geometry.carriers;
    const Trial trial = test::runTrial(tables, c, 25.0, test::backoffFor(kWideOfdm, c), 811);
    const Frame f = frameOf(tables, c, trial);
    constexpr std::size_t kEvery = 20;
    std::vector<DataSymbol> data = sentData(tables, trial, 0.0F);
    for (std::size_t d = 0; d < data.size(); ++d)
        data[d].mean = d % kEvery == 0 ? data[d].mean * dsp::Complex(0.0F, 1.0F) : dsp::Complex{};
    const ChannelEstimate aided = estimate(tables, c, trial, f, data);
    const ChannelEstimate pilots = estimate(tables, c, trial, f, {});
    std::size_t wrong = 0;
    double pull = 0.0;  // toward the wrong symbol, as a share of the way from the pilots' value
    for (std::size_t i = 0; i < tables.roles.size() && i < aided.h.size(); ++i) {
        const std::int32_t role = tables.roles[i];
        if (role < 0 || static_cast<std::size_t>(role) % kEvery != 0) continue;
        const std::complex<double> y(f.cells.at(kLtsSymbols + i / carriers, i % carriers));
        const std::complex<double> from = y / std::complex<double>(pilots.h[i]);
        const std::complex<double> to = y / std::complex<double>(aided.h[i]);
        const std::complex<double> way =
            std::complex<double>(data[static_cast<std::size_t>(role)].mean) - from;
        pull += std::real((to - from) * std::conj(way)) / std::norm(way);
        ++wrong;
    }
    pull /= static_cast<double>(wrong);
    std::printf("wrong symbols: %zu, mean pull toward them %.4f\n", wrong, pull);
    CHECK(wrong > 40);
    CHECK(pull < 0.06);
}

// Data the tables cannot hold is refused before anything is read: a count that is not the data
// cells', a mean that is not finite, a variance below 0 or not finite.
ULTRA_TEST(dataThatDoesNotFitIsRefused) {
    const Case& c = kOfdmCases[0];
    const OfdmTables tables = test::qpskTables(kWideOfdm);
    const Trial trial = test::runTrial(tables, c, 20.0, test::backoffFor(kWideOfdm, c), 812);
    const Frame f = frameOf(tables, c, trial);
    const std::vector<DataSymbol> good = sentData(tables, trial, 0.0F);
    const auto refused = [&](std::span<const DataSymbol> data) {
        ChannelEstimate out;
        out.power = 1.0;
        const bool read = estimateChannel(tables, f.cells,
                                          {.lts = &f.lts,
                                           .noise = f.noise,
                                           .prior = c.prior,
                                           .stride = trial.grid.stride,
                                           .data = data},
                                          out);
        return !read && out.h.empty();
    };
    CHECK(!refused(good));
    CHECK(refused(std::span(good).first(good.size() - 1)));
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (const DataSymbol bad :
         {DataSymbol{.mean = {nan, 0.0F}}, DataSymbol{.mean = {1.0F, 0.0F}, .variance = -1.0F},
          DataSymbol{.mean = {1.0F, 0.0F}, .variance = nan}}) {
        std::vector<DataSymbol> data = good;
        data[data.size() / 2] = bad;
        CHECK(refused(data));
    }
}

}  // namespace ultra::phy
