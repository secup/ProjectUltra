#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "channel.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "dsp/fft.hpp"
#include "ofdm_sent.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

// A frame through the analytic filter, and its grid: a CFO and a clock ratio off 1, so the
// mixing phase and the fractional windows are both exercised.
struct Stream {
    std::vector<dsp::Complex> analytic;
    OfdmGridRead grid;
    std::size_t symbols;
};

Stream streamOf(const OfdmGeometry& g) {
    const OfdmTables tables = test::tablesFor(g, Modulation::Qpsk);
    const test::Sent sent = test::send(tables, 9);
    dsp::AnalyticFilter filter(test::kAnalytic, kSampleRateHz);
    Stream out{.analytic = std::vector<dsp::Complex>(sent.audio.size()),
               .grid = {.first = static_cast<double>(test::kLead + filter.delaySamples()) + 0.37,
                        .stride = static_cast<double>(symbolSamples(g)) * (1.0 + 150e-6),
                        .cfo_hz = 7.3,
                        .backoff = 3.0},
               .symbols = kLtsSymbols + dataSymbols(tables.shape)};
    filter.process(sent.audio, out.analytic);
    return out;
}

bool sameCells(const OfdmCells& a, const OfdmCells& b) {
    return a.carriers == b.carriers && a.heard == b.heard && a.y == b.y;
}

// The one-shot read of the whole stream: every symbol heard, each FFT once.
OfdmCells readOnce(const OfdmGeometry& g, const Stream& st) {
    OfdmFrontEnd once(g);
    OfdmCells all;
    once.read(st.grid, st.analytic, st.symbols, all);
    CHECK(static_cast<std::size_t>(std::count(all.heard.begin(), all.heard.end(), 1)) ==
              st.symbols &&
          once.transforms() == st.symbols);
    return all;
}

}  // namespace

// The grid read as the stream arrives (docs/design/rx.md, OFDM step 6's budget): pushed a sample
// at a time and in pieces of up to 6000, the reader reads the cells the one-shot read reads, bit
// for bit, each symbol's FFT once (as many FFTs as heard symbols, however the stream comes).
ULTRA_TEST(theGridReaderReadsTheStreamInAnyPiecesWithEachFftOnce) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        const Stream st = streamOf(g);
        const OfdmCells all = readOnce(g, st);
        for (const std::size_t max_piece : {std::size_t{1}, std::size_t{6000}}) {
            OfdmFrontEnd front_end(g);
            OfdmGridReader reader(front_end, st.grid, st.symbols);
            sim::Random random(17);
            std::size_t have = 0;
            while (have < st.analytic.size()) {
                const std::size_t piece =
                    max_piece == 1 ? 1 : 1 + static_cast<std::size_t>(random.uniform() * 5999.0);
                have = std::min(st.analytic.size(), have + piece);
                reader.extend(std::span(st.analytic).first(have), 0);
            }
            CHECK(reader.decided() == st.symbols);
            reader.finish();
            CHECK(sameCells(reader.prefix(st.symbols), all));
            CHECK(front_end.transforms() == st.symbols);
        }
    }
}

// A stream kept from a later sample still reads every symbol whose window it holds, the earlier
// ones unheard; read through the LTS pair alone, two symbols are decided, with two FFTs, and
// their prefix is the one-shot read's; the rest read after, each FFT still once.
ULTRA_TEST(theGridReaderReadsALateStreamAndTheLtsPairAlone) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        const Stream st = streamOf(g);
        const OfdmCells all = readOnce(g, st);
        // The stream kept from the third symbol's window on: the first two unheard, the rest read.
        const auto keep = static_cast<std::size_t>(OfdmFrontEnd(g).windowStart(st.grid, 2));
        OfdmFrontEnd late_end(g);
        OfdmGridReader late(late_end, st.grid, st.symbols);
        late.extend(std::span(st.analytic).subspan(keep), keep);
        const OfdmCells tail = late.prefix(st.symbols);
        CHECK(tail.heard[0] == 0 && tail.heard[1] == 0);
        for (std::size_t s = 2; s < st.symbols; ++s)
            CHECK(tail.heard[s] == 1);
        CHECK(std::equal(tail.y.begin() + static_cast<std::ptrdiff_t>(2 * g.carriers), tail.y.end(),
                         all.y.begin() + static_cast<std::ptrdiff_t>(2 * g.carriers)));
        // The LTS pair alone: up to its second window's end, or the whole stream read through
        // the pair; then the rest, each FFT still once.
        OfdmFrontEnd lts_end(g);
        OfdmGridReader lts(lts_end, st.grid, st.symbols);
        const auto pair_end =
            static_cast<std::size_t>(lts_end.windowStart(st.grid, 1)) + g.fft_size;
        lts.extend(std::span(st.analytic).first(pair_end), 0);
        CHECK(lts.decided() == kLtsSymbols && lts_end.transforms() == kLtsSymbols);
        const OfdmCells pair = lts.prefix(kLtsSymbols);
        CHECK(pair.heard == std::vector<std::uint8_t>(kLtsSymbols, 1));
        CHECK(std::equal(pair.y.begin(), pair.y.end(), all.y.begin()));
        OfdmFrontEnd probe_end(g);
        OfdmGridReader probe(probe_end, st.grid, st.symbols);
        probe.extend(st.analytic, 0, kLtsSymbols);
        CHECK(probe.decided() == kLtsSymbols && probe_end.transforms() == kLtsSymbols);
        probe.extend(st.analytic, 0);
        CHECK(probe.symbols() == st.symbols && probe_end.transforms() == st.symbols);
        CHECK(sameCells(probe.prefix(st.symbols), all));
    }
}

}  // namespace ultra::phy
